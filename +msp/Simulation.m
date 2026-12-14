classdef Simulation < handle
    %SIMULATION Authoritative 3-D, SI-unit game simulation; no UI or timers.
    % A craft is a rigid body with lumped inertia and finite control torque.
    % Propulsion, variable mass, configurable gravity and rotating atmospheres
    % are integrated here. Visual interpolation must never modify this state.
    properties (SetAccess = private)
        State
        World
        Craft
    end

    methods
        function obj = Simulation(world, craft)
            arguments
                world (1,1) struct = msp.defaultWorld()
                craft (1,1) struct = struct()
            end
            obj.World = obj.validateWorld(world);
            obj.Craft = obj.validateCraft(craft);
            obj.reset();
        end

        function reset(obj)
            r = [obj.World.Radius; 0; 0];
            q = [0.5; 0.5; 0.5; 0.5]; % body X=east, Y=north, Z=up
            if isfield(obj.World,'Launch') || isfield(obj.World,'Rotation')
                r = msp.WorldSurface.launchPosition(obj.World,0);
                q = obj.pointingQuaternion(r,0);
            end
            obj.State = struct('t',0, 'r',r, 'v',obj.airVelocity(r), ...
                'q',q, 'omega',zeros(3,1), ...
                'maneuverDirection',zeros(3,1), 'engineDeltaV',zeros(3,1), ...
                'fuel',[obj.Craft.Fuel1;obj.Craft.Fuel2], ...
                'engineIgnited',false(2,1), ...
                'stage',1, 'phase',"pad", 'launched',false, ...
                'chute',false, 'chuteFraction',0, 'chuteCut',false, 'throttle',0, ...
                'fairingJettisoned',~isfield(obj.Craft,'Fairing'), ...
                'rcsFuel',obj.Craft.RCSFuel, 'rcsEnabled',true, ...
                'message',"发射台就绪：油门加满后点火。", ...
                'orbitAchieved',false, 'sas',"hold", 'holdQ',q, ...
                'maxAltitude',0, 'impactSpeed',0, 'scenario',"pad", ...
                'guidancePhase',"climb",'contactBodyId',"", ...
                'referenceBodyId',msp.ReferenceFrame.homeId(obj.World));
            if isfield(obj.Craft,'StackStages')
                [obj.Craft,obj.State.stage]=msp.StackStages.window(obj.Craft,1);
                obj.State.stackIndex=1; obj.State.fuel=[obj.Craft.Fuel1;obj.Craft.Fuel2];
            end
        end

        function configure(obj, craft)
            arguments
                obj
                craft (1,1) struct
            end
            nextCraft = obj.validateCraft(craft);
            obj.Craft = nextCraft;
            obj.reset();
        end

        function launch(obj)
            if obj.State.phase ~= "pad", return; end
            obj.State.launched = true;
            stage=obj.State.stage;
            if stage==3
                obj.State.throttle=0; obj.State.message="返回舱没有发动机，留在发射台。"; return;
            end
            if isfield(obj.Craft,'StackStages') && obj.Craft.StackStages(obj.State.stackIndex).Thrust==0
                obj.State.message="当前级没有发动机。"; return;
            end
            obj.State.engineIgnited(stage) = true;
            obj.State.throttle = 1;
            obj.State.message = "发动机点火；离架后开始飞行。";
        end

        function igniteEngine(obj)
            if obj.State.phase ~= "flight" || obj.State.stage > 2
                obj.State.message = "当前没有可点火的在飞发动机。";
                return;
            end
            if obj.State.engineIgnited(obj.State.stage), return; end
            obj.State.engineIgnited(obj.State.stage) = true;
            obj.State.message = string(sprintf('第 %d 级发动机已点火；推力由油门决定。',obj.State.stage));
        end

        function separateStage(obj)
            if ~obj.State.launched || obj.State.phase ~= "flight"
                obj.State.message = "离开发射台后才能分级。";
                return;
            end
            if isfield(obj.Craft,'StackStages')
                if obj.State.stage==3, return; end
                if obj.State.stage==2 && ~msp.StackStages.hasCapsule(obj.Craft)
                    obj.State.message="着陆器是最后的控制舱，已无可分离的级。"; return;
                end
                obj.State.stackIndex=obj.State.stackIndex+1;
                [obj.Craft,obj.State.stage]=msp.StackStages.window(obj.Craft,obj.State.stackIndex);
                obj.State.fuel=[obj.Craft.Fuel1;obj.Craft.Fuel2];
                obj.State.engineIgnited(:)=false; obj.State.throttle=0;
                obj.State.message="已分离第 "+(obj.State.stackIndex-1)+" 级。";
                if obj.State.stage==3, obj.State.fairingJettisoned=true; end
                return;
            end
            if obj.State.stage == 1
                obj.State.fuel(1) = 0;
                obj.State.stage = 2;
                obj.State.engineIgnited(:) = false;
                obj.State.message = "一级已分离；再次执行分级可点火二级。";
            elseif obj.State.stage == 2
                obj.State.fuel(2) = 0;
                obj.State.stage = 3;
                obj.State.engineIgnited(:) = false;
                obj.State.throttle = 0;
                obj.State.fairingJettisoned=true;
                obj.State.message = "服务舱已分离；返回舱无主发动机。";
            end
        end

        function jettisonFairing(obj)
            if obj.State.phase~="flight" || ~msp.PayloadFairing.attached(obj.Craft,obj.State)
                obj.State.message="当前没有可抛离的在飞整流罩。";
                return;
            end
            % A symmetric split carries away its own linear/angular
            % momentum. The retained craft gets no invented separation kick.
            obj.State.fairingJettisoned=true;
            obj.State.message="整流罩已抛离，载荷舱展开。";
        end

        function deployChute(obj)
            if obj.State.chuteCut
                obj.State.message = "降落伞已切离，飞行中不能重新装伞。";
                return;
            end
            if obj.State.phase ~= "flight" || obj.State.stage ~= 3
                obj.State.message = "降落伞仅用于飞行中的返回舱。";
                return;
            end
            T = obj.telemetry();
            if T.environmentAltitude > 8000 || T.environmentSurfaceSpeed > 450 || ...
                    T.dynamicPressure > 20000 || T.environmentAtmosphereHeight == 0
                obj.State.message = "暂不能开伞：需低于 8 km、空速低于 450 m/s 且动压低于 20 kPa。";
                return;
            end
            obj.State.chute = true;
            obj.State.message = "降落伞展开中。";
        end

        function cutChute(obj)
            if obj.State.phase ~= "flight" || ~obj.State.chute
                obj.State.message = "只能切离飞行中已经展开的降落伞。";
                return;
            end
            obj.State.chute = false;
            obj.State.chuteFraction = 0;
            obj.State.chuteCut = true;
            obj.State.message = "降落伞已切离；返回舱恢复自由飞行。";
        end

        function toggleRCS(obj)
            if obj.State.phase ~= "flight", return; end
            obj.State.rcsEnabled = ~obj.State.rcsEnabled;
            if obj.State.rcsEnabled
                obj.State.message = "RCS 已启用：姿态喷口按需消耗推进剂。";
            else
                obj.State.message = "RCS 已关闭：保留反作用轮与发动机推力矢量控制。";
            end
        end

        function event=coast(obj,duration)
            % Cruise with engines and attitude actuators idle. Stop at the
            % first atmosphere so step() can resume drag and powered flight.
            if ~obj.validScalar(duration) || duration<0 || ~isfinite(obj.State.t+duration)
                error('msp:InvalidStep','滑行时间必须为非负有限秒数。');
            end
            if obj.State.phase~="flight"
                error('msp:InvalidCoast','只有在飞的航天器可以执行无动力滑行。');
            end
            world=obj.World;
            if ~msp.GravityModel.isNBody(world)
                % The legacy flight model interacts only with its home body.
                if isfield(world,'System'), world=rmfield(world,'System'); end
            end
            finish=obj.State.t+duration;
            options=struct('Boundary',"atmosphere",'Samples',2,'MaxStep',600, ...
                'RelTol',2e-10,'AbsTol',[.002;.002;.002;1e-7;1e-7;1e-7],'DenseOutput',true);
            while true
                old=obj.State;
                interval=min(7*86400,finish-old.t);
                coastPath=msp.TrajectoryPredictor.propagate(world,old.t,old.r,old.v,interval,options);
                event=coastPath.Event;
                if ~msp.GravityModel.isNBody(world) && event.Kind~="none"
                    event.BodyId=msp.ReferenceFrame.homeId(obj.World);
                end
                if duration==0, return; end
                state=old;
                state.throttle=0; state.sas="manual"; state.maneuverDirection=zeros(3,1);
                if old.sas~="manual", state.holdQ=old.q; end
                homeId=msp.ReferenceFrame.homeId(obj.World);
                for segment=coastPath.Segments
                    % Track navigation hysteresis along the accepted curve,
                    % including a flyby that both starts and ends at Earth SOI.
                    for tau=[.5 1]*segment.Fraction
                        sample=segment.Coefficients*[1;tau;tau^2;tau^3;tau^4];
                        sampleTime=segment.Time+tau*segment.Step;
                        state.referenceBodyId=msp.ReferenceFrame.select(obj.World,sampleTime, ...
                            sample(1:3),state.referenceBodyId);
                        state.maxAltitude=max(state.maxAltitude,norm(sample(1:3))-world.Radius);
                        if ~state.orbitAchieved && state.referenceBodyId==homeId
                            [ap,pe]=obj.apsides(sample(1:3),sample(4:6),world);
                            state.orbitAchieved=isfinite(ap) && pe>world.AtmosphereHeight+1000;
                        end
                    end
                    start=segment.Coefficients(:,1);
                    if dot(start(1:3),start(4:6))>0 && dot(sample(1:3),sample(4:6))<0
                        % Preserve the peak altitude when apoapsis falls
                        % between outputs, including a long fast-forward.
                        radial=@(u)-norm(segment.Coefficients(1:3,:)*[1;u;u^2;u^3;u^4]);
                        [~,negativeRadius]=fminbnd(radial,0,segment.Fraction);
                        state.maxAltitude=max(state.maxAltitude,-negativeRadius-world.Radius);
                    end
                end
                state.r=coastPath.EndPosition; state.v=coastPath.EndVelocity;
                state.t=coastPath.EndTime;
                [state.q,state.omega]=obj.freeRotation(old,state.t-old.t);
                if state.chute, state.chuteFraction=min(1,old.chuteFraction+(state.t-old.t)/3); end
                if state.orbitAchieved && ~old.orbitAchieved
                    state.message="稳定轨道达成：远地点与近地点均在大气层外。";
                end
                obj.State=state;
                if event.Kind=="surface"
                    % The integrator has already located contact: process
                    % its state through the same landing/impact classifier.
                    if msp.GravityModel.isNBody(world)
                        obj.contactGround(state,0,struct('Fraction',1,'BodyId',event.BodyId));
                    else
                        obj.contactGround(state,0);
                    end
                end
                obj.updateReference();
                if event.Kind~="none" || state.t>=finish, return; end
            end
        end

        function step(obj, dt, controls)
            arguments
                obj
                dt
                controls (1,1) struct = struct()
            end
            if ~isnumeric(dt) || ~isscalar(dt) || ~isreal(dt) || ~isfinite(dt) || dt < 0
                error('msp:InvalidStep','dt must be a finite, nonnegative real scalar.');
            end
            controls = obj.validateControls(controls);
            if ~ismember(obj.State.phase,["pad","flight"]) || dt == 0, return; end
            if controls.sas ~= obj.State.sas
                obj.State.holdQ = obj.State.q;
            end
            if controls.sas == "maneuver" && norm(controls.targetDirection) <= 1e-8 && ...
                    norm(obj.State.maneuverDirection) > 1e-8
                obj.State.holdQ = obj.State.q;
            end
            obj.State.sas = controls.sas;
            obj.State.maneuverDirection = controls.targetDirection;
            remaining = double(dt);
            obj.updateReference();
            while remaining > 1e-10 && ismember(obj.State.phase,["pad","flight"])
                h = min(0.05, remaining);
                environment=[];
                if msp.GravityModel.isNBody(obj.World)
                    environment=msp.GravityModel.environment(obj.World,obj.State.t,obj.State.r);
                    if obj.State.phase=="flight"
                        h=min(h,msp.GravityModel.stepLimit(obj.World,obj.State.t,obj.State.r,obj.State.v));
                    end
                end
                throttle = controls.throttle;
                target = obj.State.holdQ;
                if controls.sas == "ascent"
                    [target,throttle] = obj.ascentGuidance();
                elseif controls.sas == "surface-retrograde"
                    reference=msp.ReferenceFrame.describe(obj.World,obj.State.t, ...
                        obj.State.r,obj.State.v,obj.State.referenceBodyId);
                    groundRelative=obj.State.v-reference.AirVelocity;
                    if norm(groundRelative)>.2
                        target=obj.pointingQuaternion(-groundRelative,obj.State.t,reference.World);
                    end
                elseif ismember(controls.sas,["prograde","retrograde", ...
                        "normal","antinormal","radial","antiradial"])
                    [reference,referenceVelocity]=msp.ReferenceFrame.navigation( ...
                        struct('State',obj.State,'World',obj.World));
                    [basis,valid] = msp.NavigationFrame.basis(reference.Position,referenceVelocity);
                    column = 1;
                    if ismember(controls.sas,["normal","antinormal"]), column = 3; end
                    if ismember(controls.sas,["radial","antiradial"]), column = 2; end
                    if column ~= 2 && norm(referenceVelocity) <= .5, valid(column) = false; end
                    if valid(column)
                        direction = basis(:,column);
                        if ismember(controls.sas,["retrograde","antinormal","antiradial"])
                            direction = -direction;
                        end
                        target = obj.pointingQuaternion(direction,obj.State.t,reference.World);
                    end
                elseif controls.sas == "maneuver" && norm(obj.State.maneuverDirection) > 1e-8
                    reference=msp.ReferenceFrame.describe(obj.World,obj.State.t, ...
                        obj.State.r,obj.State.v,obj.State.referenceBodyId);
                    target = obj.pointingQuaternion(obj.State.maneuverDirection,obj.State.t,reference.World);
                end
                obj.State.throttle = throttle;
                [thrust,flow] = obj.engine(throttle);
                stage = obj.State.stage;
                if stage <= 2 && flow > 0
                    h = min(h,obj.State.fuel(stage)/flow);
                end
                mass = obj.totalMass();
                if obj.State.phase == "flight"
                    rho = obj.density(norm(obj.State.r)-obj.World.Radius);
                    relative = obj.State.v-obj.airVelocity(obj.State.r);
                    if ~isempty(environment)
                        rho=environment.Density; relative=obj.State.v-environment.AirVelocity;
                    end
                    fraction = obj.State.chuteFraction;
                    if obj.State.chute, fraction = min(1,fraction+h/3); end
                    rate = msp.Aerodynamics.linearRateBound(stage,obj.Craft, ...
                        relative,obj.State.omega,rho,fraction,mass,obj.State);
                    % Bound the quadratic-drag relaxation time as well as
                    % rotation; a light capsule can have a stiff open chute.
                    if rate > 0, h = min(h,.4/rate); end
                end
                if h < 1e-10
                    if stage <= 2, obj.State.fuel(stage) = 0; end
                    continue;
                end
                old = obj.State;
                burned = flow*h;
                if stage <= 2
                    obj.State.fuel(stage) = max(0,obj.State.fuel(stage)-burned);
                end
                obj.State.t = obj.State.t+h;
                if old.phase == "pad"
                    g = obj.World.Mu/norm(old.r)^2;
                    if ~isempty(environment)
                        g=-dot(msp.GravityModel.acceleration(obj.World,old.t,old.r),old.r/norm(old.r));
                    end
                    % Pad reaction cancels gravity until radial thrust wins.
                    % Rotation and ground-relative velocity stay consistent.
                    obj.State.r = msp.WorldSurface.launchPosition(obj.World,obj.State.t);
                    obj.State.v = obj.airVelocity(obj.State.r);
                    obj.State.q = obj.pointingQuaternion(obj.State.r);
                    obj.State.holdQ = obj.State.q;
                    obj.State.omega = zeros(3,1);
                    if obj.State.launched && thrust/mass > g
                        obj.State.phase = "flight";
                        obj.State.message = "起飞！";
                    elseif obj.State.launched
                        obj.State.message = "推重比不足，火箭仍在发射台。";
                    end
                else
                    [engineForceBody,rcsUsed] = obj.advanceAttitude(h,controls,target,mass,thrust,environment);
                    obj.State.rcsFuel = max(0,obj.State.rcsFuel-rcsUsed);
                    burned = burned+rcsUsed;
                    qMid = obj.normalizeQuaternion(old.q+obj.State.q);
                    thrustForce = obj.rotateVector(qMid,engineForceBody);
                    omegaMid = (old.omega+obj.State.omega)/2;
                    if obj.State.chute
                        obj.State.chuteFraction = min(1,obj.State.chuteFraction+h/3);
                    end
                    y0 = [old.r;old.v];
                    chute = (old.chuteFraction+obj.State.chuteFraction)/2;
                    k1 = obj.rhs(old.t,y0,mass,thrustForce,qMid,omegaMid,chute);
                    k2 = obj.rhs(old.t+h/2,y0+h*k1/2,mass-burned/2,thrustForce,qMid,omegaMid,chute);
                    k3 = obj.rhs(old.t+h/2,y0+h*k2/2,mass-burned/2,thrustForce,qMid,omegaMid,chute);
                    k4 = obj.rhs(old.t+h,y0+h*k3,mass-burned,thrustForce,qMid,omegaMid,chute);
                    y = y0+h*(k1+2*k2+2*k3+k4)/6;
                    obj.State.r = y(1:3);
                    obj.State.v = y(4:6);
                    % Track only the actual engine contribution, using the
                    % identical force and mass weights as translational RK4.
                    % Gravity, drag and paired RCS jets never count as a burn.
                    reciprocalMass = (1/mass+4/(mass-burned/2)+1/(mass-burned))/6;
                    obj.State.engineDeltaV = old.engineDeltaV+h*reciprocalMass*thrustForce;
                    if ~isempty(environment)
                        hit=msp.GravityModel.firstContact(obj.World,old.t,old.r,obj.State.t,obj.State.r);
                        if isfinite(hit.Fraction), obj.contactGround(old,h,hit); end
                    elseif norm(obj.State.r) <= obj.World.Radius
                        obj.contactGround(old,h);
                    end
                end
                altitude = max(0,norm(obj.State.r)-obj.World.Radius);
                obj.State.maxAltitude = max(obj.State.maxAltitude,altitude);
                obj.updateReference();
                if obj.State.phase == "flight" && ~obj.State.orbitAchieved && ...
                        obj.State.referenceBodyId==msp.ReferenceFrame.homeId(obj.World)
                    [ap,pe] = obj.apsides();
                    if isfinite(ap) && pe > obj.World.AtmosphereHeight+1000
                        obj.State.orbitAchieved = true;
                        obj.State.message = "稳定轨道达成：远地点与近地点均在大气层外。";
                    end
                end
                remaining = remaining-h;
            end
        end

        function [T,reference] = telemetry(obj)
            s = obj.State;
            reference=msp.ReferenceFrame.describe(obj.World,s.t,s.r,s.v,s.referenceBodyId);
            w=reference.World; r=reference.Position; v=reference.Velocity;
            rmag = norm(r);
            up = r/rmag;
            air = s.v-reference.AirVelocity;
            environment=msp.GravityModel.environment(obj.World,s.t,s.r);
            environmentAir=s.v-environment.AirVelocity;
            vertical = dot(v,up);
            horizontal = norm(v-vertical*up);
            [ap,pe] = obj.apsides(r,v,w);
            [homeAp,homePe] = obj.apsides();
            [thrust,~] = obj.engine(s.throttle);
            authority = msp.AttitudeActuators.limits(obj.Craft,s.stage,thrust,s.rcsFuel,s.rcsEnabled);
            mass = obj.totalMass();
            axis = obj.rotateVector(s.q,[0;0;1]);
            local = msp.WorldSurface.localBasis(r,w,s.t);
            east = local(:,1); north = local(:,2);
            horizontalAxis = axis-dot(axis,up)*up;
            pitch = asind(max(-1,min(1,dot(axis,up))));
            if norm(horizontalAxis) < 1e-10
                heading = 90;
            else
                heading = mod(atan2d(dot(axis,east),dot(axis,north)),360);
            end
            right = obj.rotateVector(s.q,[1;0;0]);
            % Zero roll puts body +Y along the projected local zenith, as
            % used by the attitude ball; fixed world north is not local up.
            refUp = up-dot(up,axis)*axis;
            if norm(refUp) > 1e-10
                refUp = refUp/norm(refUp);
                refRight = cross(refUp,axis);
            else
                % At vertical pitch the horizon cannot define roll. Choose
                % body +X=east as the explicit fallback, matching the pad
                % attitude and the heading=90 convention above.
                refRight = east-dot(east,axis)*axis;
                refRight = refRight/norm(refRight);
            end
            roll = atan2d(dot(cross(refRight,right),axis),dot(refRight,right));
            if s.stage <= 2
                capacity = [obj.Craft.Fuel1;obj.Craft.Fuel2];
                fraction = s.fuel(s.stage)/max(eps,capacity(s.stage));
            else
                fraction = 0;
            end
            T = struct('altitude',max(0,rmag-w.Radius), ...
                'speed',norm(v), 'surfaceSpeed',norm(air), ...
                'verticalSpeed',vertical, 'horizontalSpeed',horizontal, ...
                'mass',mass, 'fuelFraction',fraction, 'apoapsis',ap, ...
                'periapsis',pe, 'thrust',thrust, ...
                'twr',thrust/(mass*w.Mu/rmag^2), ...
                'dynamicPressure',0.5*environment.Density*dot(environmentAir,environmentAir), ...
                'deltaV',obj.remainingDeltaV(), 'pitchDeg',pitch, ...
                'headingDeg',heading, 'rollDeg',roll, 'phase',s.phase, ...
                'stage',s.stage, 'message',s.message, 't',s.t, ...
                'orbitAchieved',s.orbitAchieved, 'sas',s.sas, ...
                'targetAltitude',obj.World.TargetAltitude, ...
                'maxAltitude',s.maxAltitude, 'impactSpeed',s.impactSpeed, ...
                'scenario',s.scenario, 'chuteFraction',s.chuteFraction, ...
                'rcsEnabled',s.rcsEnabled,'rcsFuel',s.rcsFuel, ...
                'reactionWheelLimit',authority.Wheel, ...
                'gimbalTorqueLimit',authority.Gimbal,'rcsTorqueLimit',authority.Rcs, ...
                'referenceBodyId',reference.Id,'referenceName',reference.Name, ...
                'referenceAtmosphereHeight',w.AtmosphereHeight, ...
                'homeAltitude',max(0,norm(s.r)-obj.World.Radius), ...
                'homeApoapsis',homeAp,'homePeriapsis',homePe, ...
                'homeVerticalSpeed',dot(s.v,s.r)/norm(s.r), ...
                'environmentBodyId',environment.BodyId,'environmentAltitude',max(0,environment.Altitude), ...
                'environmentSurfaceSpeed',norm(environmentAir), ...
                'environmentAtmosphereHeight',environment.World.AtmosphereHeight);
        end

        function data = snapshot(obj)
            [telemetry,reference]=obj.telemetry();
            data = struct('Version',1,'State',obj.State, ...
                'World',obj.World,'Craft',obj.Craft,'Telemetry',telemetry,'Reference',reference);
            if isfield(obj.World,'System')
                data.Celestial = msp.CelestialEphemeris.stateAt(obj.World.System,obj.State.t);
            end
        end

        function data = exportState(obj)
            data = struct('Version',1,'World',obj.World,'Craft',obj.Craft,'State',obj.State);
        end

        function importState(obj,data)
            obj.restore(data);
        end

        function restore(obj,data)
            % Validate into a temporary model: a malformed save is atomic.
            if ~isstruct(data) || ~isscalar(data) || ...
                    ~all(isfield(data,{'World','Craft','State'})) || ...
                    (isfield(data,'Version') && ~isequal(data.Version,1))
                error('msp:InvalidSnapshot','Unrecognized save structure or version.');
            end
            candidate = msp.Simulation(data.World,data.Craft);
            s = data.State;
            if ~isstruct(s) || ~isscalar(s)
                error('msp:InvalidSnapshot','State must be a scalar structure.');
            end
            legacyIgnition = ~isfield(s,'engineIgnited');
            base = candidate.State;
            required = {'t','r','v','q','omega','fuel','stage','phase','launched', ...
                'chute','throttle','message','orbitAchieved'};
            if ~all(isfield(s,required))
                error('msp:InvalidSnapshot','Save is missing required state fields.');
            end
            names = fieldnames(base);
            for k = 1:numel(names)
                if isfield(s,names{k}), base.(names{k}) = s.(names{k}); end
            end
            s = base;
            if isfield(candidate.Craft,'StackStages')
                validateattributes(s.stackIndex,{'numeric'},{'scalar','integer','>=',1,'<=',numel(candidate.Craft.StackStages)+1});
                [candidate.Craft,mode]=msp.StackStages.window(candidate.Craft,s.stackIndex);
                if s.stage~=mode, error('msp:InvalidSnapshot','分级状态不一致。'); end
            end
            vectors = {'r','v','q','omega','fuel','holdQ','maneuverDirection','engineDeltaV'};
            lengths = [3 3 4 3 2 4 3 3];
            for k = 1:numel(vectors)
                x = s.(vectors{k});
                if ~isnumeric(x) || ~isreal(x) || ~isvector(x) || ...
                        numel(x) ~= lengths(k) || any(~isfinite(x))
                    error('msp:InvalidSnapshot','State vector %s is invalid.',vectors{k});
                end
                s.(vectors{k}) = double(x(:));
            end
            numericFields = {'t','stage','throttle','chuteFraction','maxAltitude','impactSpeed','rcsFuel'};
            for k = 1:numel(numericFields)
                if ~obj.validScalar(s.(numericFields{k}))
                    error('msp:InvalidSnapshot','Invalid numeric state.');
                end
            end
            if norm(s.q) < 1e-8 || norm(s.holdQ) < 1e-8 || ...
                    ~isfinite(norm(s.q)) || ~isfinite(norm(s.holdQ)) || ...
                    ~isfinite(norm(s.r)) || norm(s.r) < candidate.World.Radius-1 || ...
                    s.t < 0 || ~ismember(s.stage,[1 2 3]) || ...
                    s.throttle < 0 || s.throttle > 1 || ...
                    s.chuteFraction < 0 || s.chuteFraction > 1 || ...
                    s.maxAltitude < 0 || s.impactSpeed < 0 || ...
                    s.rcsFuel < 0 || s.rcsFuel > candidate.Craft.RCSFuel || ...
                    any(s.fuel < 0) || any(s.fuel > [candidate.Craft.Fuel1;candidate.Craft.Fuel2]+1e-8)
                error('msp:InvalidSnapshot','State lies outside physical bounds.');
            end
            for name = ["phase","sas","scenario","guidancePhase","message","contactBodyId","referenceBodyId"]
                value = s.(name);
                if ~(ischar(value) && isrow(value)) && ~(isstring(value) && isscalar(value))
                    error('msp:InvalidSnapshot','Invalid text state.');
                end
                s.(name) = string(value);
            end
            if ~ismember(s.phase,["pad","flight","landed","crashed"]) || ...
                    ~ismember(s.sas,["hold","manual","prograde","retrograde","ascent", ...
                        "normal","antinormal","radial","antiradial","maneuver","surface-retrograde"])
                error('msp:InvalidSnapshot','Invalid flight state or control mode.');
            end
            referenceIds=msp.ReferenceFrame.homeId(candidate.World);
            if isfield(candidate.World,'System'), referenceIds=string({candidate.World.System.Bodies.Id}); end
            if ~any(referenceIds==s.referenceBodyId)
                error('msp:InvalidSnapshot','Unknown navigation reference body.');
            end
            if s.contactBodyId~="" && (~any(referenceIds==s.contactBodyId) || ...
                    (~msp.GravityModel.isNBody(candidate.World) && ...
                    s.contactBodyId~=msp.ReferenceFrame.homeId(candidate.World)))
                error('msp:InvalidSnapshot','Unknown physical contact body.');
            end
            for name = ["launched","chute","chuteCut","orbitAchieved","rcsEnabled","fairingJettisoned"]
                if ~islogical(s.(name)) || ~isscalar(s.(name))
                    error('msp:InvalidSnapshot','State flags must be scalar logicals.');
                end
            end
            if ~islogical(s.engineIgnited) || ~isvector(s.engineIgnited) || numel(s.engineIgnited) ~= 2
                error('msp:InvalidSnapshot','Engine ignition flags must be a logical two-vector.');
            end
            s.engineIgnited = s.engineIgnited(:);
            if legacyIgnition && s.launched && s.stage <= 2
                s.engineIgnited(s.stage) = true;
            end
            surfaceRadius = candidate.World.Radius;
            if s.phase == "pad" && isfield(candidate.World,'Launch')
                surfaceRadius = norm(msp.WorldSurface.launchPosition(candidate.World,s.t));
            end
            surfaceDistance=norm(s.r);
            if msp.GravityModel.isNBody(candidate.World)
                bodyId=s.contactBodyId;
                if bodyId=="", bodyId=candidate.World.BodyId; end
                if ~any(string({candidate.World.System.Bodies.Id})==bodyId)
                    error('msp:InvalidSnapshot','Unknown contact body.');
                end
                if ismember(s.phase,["landed","crashed"])
                    contact=msp.GravityModel.environment(candidate.World,s.t,s.r,bodyId);
                    surfaceRadius=contact.World.Radius; surfaceDistance=norm(contact.RelativePosition);
                end
                if msp.GravityModel.surfaceClearance(candidate.World,s.t,s.r)<-1
                    error('msp:InvalidSnapshot','Craft lies inside a body.');
                end
            end
            if (s.phase ~= "pad" && ~s.launched) || ...
                    (s.chute && s.stage ~= 3) || (~s.chute && s.chuteFraction > 0) || ...
                    (s.chute && s.chuteCut) || (~s.launched && any(s.engineIgnited)) || ...
                    (s.stage == 1 && s.engineIgnited(2)) || ...
                    (s.phase ~= "flight" && abs(surfaceDistance-surfaceRadius) > 1) || ...
                    ~ismember(s.guidancePhase,["climb","coast","circularize","orbit"])
                error('msp:InvalidSnapshot','Inconsistent flight-state fields.');
            end
            s.q = obj.normalizeQuaternion(s.q);
            s.holdQ = obj.normalizeQuaternion(s.holdQ);
            if s.stage >= 2, s.fuel(1) = 0; s.engineIgnited(1) = false; end
            if s.stage == 3, s.fuel(2) = 0; s.engineIgnited(2) = false; end
            if s.stage==3 || ~isfield(candidate.Craft,'Fairing'), s.fairingJettisoned=true; end
            candidate.State=s;
            candidate.updateReference();
            obj.World = candidate.World;
            obj.Craft = candidate.Craft;
            obj.State = candidate.State;
        end

        function loadScenario(obj,name)
            arguments
                obj
                name {mustBeTextScalar}
            end
            name = string(name);
            if ~ismember(name,["pad","orbit","return"])
                error('msp:InvalidScenario','Unknown scenario.');
            end
            obj.reset();
            obj.State.scenario = name;
            if name == "orbit"
                radius = obj.World.Radius+obj.World.TargetAltitude;
                obj.State.r = [radius;0;0];
                obj.State.v = [0;sqrt(obj.World.Mu/radius);0];
                % Level, eastward attitude makes the local horizon easy to
                % read: body X=north, Y=up, Z=east at this initial position.
                obj.State.q = [0.5;-0.5;-0.5;-0.5];
                obj.State.holdQ = obj.State.q;
                obj.State.stage = 2;
                obj.State.fuel = [0;obj.Craft.Fuel2*0.6];
                obj.State.phase = "flight";
                obj.State.launched = true;
                obj.State.engineIgnited(2) = true;
                obj.State.fairingJettisoned=true;
                obj.State.message = "轨道练习：从圆轨道开始，可练习逆行点火与返回。";
            elseif name == "return"
                obj.State.r = [obj.World.Radius+15000;0;0];
                obj.State.v = obj.airVelocity(obj.State.r)+[-180;80;0];
                obj.State.stage = 3;
                obj.State.fairingJettisoned=true;
                obj.State.fuel = [0;0];
                obj.State.phase = "flight";
                obj.State.launched = true;
                obj.State.message = "返回练习：返回舱已就绪，观察速度并择机开伞。";
            end
            if isfield(obj.Craft,'StackStages') && name~="pad"
                n=numel(obj.Craft.StackStages);
                capsuleReturn=name=="return" && msp.StackStages.hasCapsule(obj.Craft);
                obj.State.stackIndex=max(1,n+double(capsuleReturn));
                [obj.Craft,obj.State.stage]=msp.StackStages.window(obj.Craft,obj.State.stackIndex);
                if name=="return" && ~capsuleReturn
                    obj.State.fuel=[0;obj.Craft.Fuel2*.6]; obj.State.engineIgnited(2)=true;
                    obj.State.message="返回练习：着陆器已就绪，可用发动机减速。";
                elseif obj.State.stage==3
                    obj.State.fuel(:)=0; obj.State.engineIgnited(:)=false;
                end
            end
            obj.State.maxAltitude = max(0,norm(obj.State.r)-obj.World.Radius);
            obj.updateReference();
        end
    end

    methods (Access = private)
        function [q,omega]=freeRotation(obj,state,duration)
            % Exact torque-free solution for the model's axisymmetric stack.
            % The body precesses about its conserved inertial momentum while
            % the transverse angular velocity rotates in body coordinates.
            q=state.q; omega=state.omega;
            if duration==0 || norm(omega)==0, return; end
            geometry=msp.Aerodynamics.geometry(state.stage,obj.Craft,state);
            inertia=msp.PayloadFairing.inertia(obj.Craft,state,geometry,obj.totalMass());
            momentum=obj.rotateVector(q,inertia.*omega);
            halfTurn=.5*duration*norm(momentum)/inertia(1);
            precession=[cos(halfTurn);sin(halfTurn)*momentum/norm(momentum)];
            spin=duration*(inertia(3)/inertia(1)-1)*omega(3);
            axial=[cos(spin/2);0;0;-sin(spin/2)];
            q=obj.normalizeQuaternion(obj.multiplyQuaternion(precession,obj.multiplyQuaternion(q,axial)));
            omega(1:2)=[cos(spin) -sin(spin);sin(spin) cos(spin)]*omega(1:2);
        end

        function updateReference(obj)
            if obj.State.phase=="pad"
                obj.State.referenceBodyId=msp.ReferenceFrame.homeId(obj.World);
            elseif ismember(obj.State.phase,["landed","crashed"]) && obj.State.contactBodyId~=""
                obj.State.referenceBodyId=obj.State.contactBodyId;
            else
                obj.State.referenceBodyId=msp.ReferenceFrame.select(obj.World, ...
                    obj.State.t,obj.State.r,obj.State.referenceBodyId);
            end
        end

        function controls = validateControls(obj,controls)
            defaults = struct('throttle',obj.State.throttle,'pitch',0,'yaw',0,'roll',0, ...
                'sas',obj.State.sas,'targetDirection',obj.State.maneuverDirection);
            fields = fieldnames(defaults);
            for k = 1:numel(fields)
                if ~isfield(controls,fields{k}), controls.(fields{k}) = defaults.(fields{k}); end
            end
            for name = ["throttle","pitch","yaw","roll"]
                if ~obj.validScalar(controls.(name))
                    error('msp:InvalidControl','Controls must be finite real scalars.');
                end
            end
            if controls.throttle < 0 || controls.throttle > 1 || ...
                    any(abs([controls.pitch controls.yaw controls.roll]) > 1)
                error('msp:InvalidControl','Control value outside its limits.');
            end
            if ~(ischar(controls.sas) && isrow(controls.sas)) && ...
                    ~(isstring(controls.sas) && isscalar(controls.sas))
                error('msp:InvalidControl','Invalid SAS mode.');
            end
            controls.sas = string(controls.sas);
            if ~ismember(controls.sas,["hold","manual","prograde","retrograde","ascent", ...
                    "normal","antinormal","radial","antiradial","maneuver","surface-retrograde"])
                error('msp:InvalidControl','Unknown SAS mode.');
            end
            direction = controls.targetDirection;
            if isempty(direction), direction = zeros(3,1); end
            if ~isnumeric(direction) || ~isreal(direction) || ...
                    ~isvector(direction) || numel(direction) ~= 3 || ...
                    any(~isfinite(direction)) || ~isfinite(norm(direction))
                error('msp:InvalidControl','Target direction must be a finite three-vector.');
            end
            controls.targetDirection = double(direction(:));
        end

        function mass = totalMass(obj)
            mass = obj.Craft.PayloadMass+obj.State.rcsFuel+msp.PayloadFairing.mass(obj.Craft,obj.State);
            if obj.State.stage <= 2, mass = mass+obj.Craft.Dry2+obj.State.fuel(2); end
            if obj.State.stage == 1, mass = mass+obj.Craft.Dry1+obj.State.fuel(1); end
        end

        function [thrust,flow] = engine(obj,throttle)
            thrust = 0; flow = 0;
            if ~obj.State.launched || obj.State.stage > 2 || ...
                    ~ismember(obj.State.phase,["pad","flight"]), return; end
            stage = obj.State.stage;
            if ~obj.State.engineIgnited(stage), return; end
            if obj.State.fuel(stage) <= 1e-9, return; end
            thrusts = [obj.Craft.Thrust1 obj.Craft.Thrust2];
            impulses = [obj.Craft.Isp1 obj.Craft.Isp2];
            thrust = throttle*thrusts(stage);
            flow = thrust/(impulses(stage)*9.80665);
        end

        function dv = remainingDeltaV(obj)
            dv = 0;
            if isfield(obj.Craft,'StackStages')
                stages=obj.Craft.StackStages; mass=obj.totalMass();
                for k=obj.State.stackIndex:numel(stages)
                    fuel=stages(k).Fuel;
                    if k==obj.State.stackIndex, fuel=obj.State.fuel(obj.State.stage); end
                    if stages(k).Thrust>0, dv=dv+9.80665*stages(k).Isp*log(mass/(mass-fuel)); end
                    mass=mass-fuel-stages(k).Dry;
                end
                return;
            end
            if obj.State.stage <= 2
                upperDry = obj.Craft.PayloadMass+obj.State.rcsFuel+obj.Craft.Dry2+ ...
                    msp.PayloadFairing.mass(obj.Craft,obj.State);
                upperWet = upperDry+obj.State.fuel(2);
                dv = 9.80665*obj.Craft.Isp2*log(upperWet/upperDry);
                if obj.State.stage == 1
                    lowerDry = upperWet+obj.Craft.Dry1;
                    dv = dv+9.80665*obj.Craft.Isp1*log((lowerDry+obj.State.fuel(1))/lowerDry);
                end
            end
        end

        function air = airVelocity(obj,r)
            air = cross(msp.WorldSurface.angularVelocity(obj.World),r);
        end

        function rho = density(obj,altitude)
            if obj.World.AtmosphereHeight <= 0 || altitude >= obj.World.AtmosphereHeight
                rho = 0; return;
            end
            altitude = max(0,altitude);
            rho = obj.World.SeaLevelDensity*exp(-altitude/obj.World.ScaleHeight);
            x = max(0,min(1,(altitude/obj.World.AtmosphereHeight-0.8)/0.2));
            rho = rho*(1-3*x^2+2*x^3); % smooth atmosphere ceiling
        end

        function dy = rhs(obj,time,y,mass,thrustForce,q,omega,chute)
            r = y(1:3); v = y(4:6);
            radius = max(norm(r),obj.World.Radius*0.5);
            relative = obj.rotateVector(obj.conjugate(q),v-obj.airVelocity(r));
            rho=obj.density(radius-obj.World.Radius);
            if msp.GravityModel.isNBody(obj.World)
                environment=msp.GravityModel.environment(obj.World,time,r);
                relative=obj.rotateVector(obj.conjugate(q),v-environment.AirVelocity);
                rho=environment.Density;
            end
            aerodynamic = msp.Aerodynamics.loads(obj.State.stage,obj.Craft, ...
                relative,omega,rho,chute,obj.State);
            aerodynamic = obj.rotateVector(q,aerodynamic);
            acceleration = msp.GravityModel.acceleration(obj.World,time,r)+(thrustForce+aerodynamic)/mass;
            dy = [v;acceleration];
        end

        function [engineForceBody,rcsUsed] = advanceAttitude(obj,h,controls,target,mass,thrust,environment)
            stage = obj.State.stage;
            geometry = msp.Aerodynamics.geometry(stage,obj.Craft,obj.State);
            inertia = msp.PayloadFairing.inertia(obj.Craft,obj.State,geometry,mass);
            omega = obj.State.omega;
            manual = [controls.pitch;controls.yaw;controls.roll];
            authority = msp.AttitudeActuators.limits(obj.Craft,stage,thrust, ...
                obj.State.rcsFuel,obj.State.rcsEnabled);
            if controls.sas == "manual"
                demand = authority.Combined.*manual;
            else
                qe = obj.multiplyQuaternion(obj.conjugate(obj.State.q),target);
                if qe(1) < 0, qe = -qe; end
                desiredAcceleration = 2.5*qe(2:4)-1.8*omega;
                demand = inertia.*desiredAcceleration+cross(omega,inertia.*omega);
                demand = demand+authority.Combined.*manual;
                if any(manual ~= 0) && controls.sas == "hold"
                    obj.State.holdQ = obj.State.q;
                end
            end
            % The controller requests torque. Independent, finite actuators
            % allocate it; environmental torque is never clipped by SAS.
            actuation = msp.AttitudeActuators.allocate(demand,obj.Craft,stage, ...
                thrust,obj.State.rcsFuel,h,obj.State.rcsEnabled);
            engineForceBody = actuation.EngineForceBody;
            rcsUsed = actuation.RcsConsumed;
            relative = obj.State.v-obj.airVelocity(obj.State.r);
            rho = obj.density(norm(obj.State.r)-obj.World.Radius);
            if ~isempty(environment)
                relative=obj.State.v-environment.AirVelocity; rho=environment.Density;
            end
            chute = obj.State.chuteFraction;
            if obj.State.chute, chute = min(1,chute+h/6); end
            relativeBody = obj.rotateVector(obj.conjugate(obj.State.q),relative);
            rate = msp.Aerodynamics.angularRateBound(stage,obj.Craft, ...
                relativeBody,omega,rho,chute,inertia,obj.State);
            rate = max(rate,sqrt(norm(actuation.Torque./inertia)));
            count = max(1,ceil(h*max(1,rate)/.25));
            rotationStep = h/count;
            state = [obj.State.q;omega];
            for k = 1:count
                a1 = obj.attitudeDerivative(state,inertia,actuation.Torque,relative,rho,chute);
                a2 = obj.attitudeDerivative(state+rotationStep*a1/2,inertia,actuation.Torque,relative,rho,chute);
                a3 = obj.attitudeDerivative(state+rotationStep*a2/2,inertia,actuation.Torque,relative,rho,chute);
                a4 = obj.attitudeDerivative(state+rotationStep*a3,inertia,actuation.Torque,relative,rho,chute);
                state = state+rotationStep*(a1+2*a2+2*a3+a4)/6;
                state(1:4) = obj.normalizeQuaternion(state(1:4));
            end
            obj.State.q = state(1:4);
            obj.State.omega = state(5:7);
        end

        function derivative = attitudeDerivative(obj,state,inertia,controlTorque,relative,rho,chute)
            q = obj.normalizeQuaternion(state(1:4));
            omega = state(5:7);
            relativeBody = obj.rotateVector(obj.conjugate(q),relative);
            [~,aeroTorque] = msp.Aerodynamics.loads(obj.State.stage,obj.Craft, ...
                relativeBody,omega,rho,chute,obj.State);
            qDerivative = .5*obj.multiplyQuaternion(q,[0;omega]);
            derivative = [qDerivative;obj.angularDerivative(omega,inertia,controlTorque+aeroTorque)];
        end

        function [ap,pe] = apsides(obj,r,v,world)
            % No arguments deliberately means the home mission/ascent orbit.
            if nargin<2, r=obj.State.r; v=obj.State.v; world=obj.World; end
            radius = norm(r); mu = world.Mu;
            h = cross(r,v);
            eccentricity = norm(cross(v,h)/mu-r/radius);
            parameter = dot(h,h)/mu;
            pe = parameter/(1+eccentricity)-world.Radius;
            energy = dot(v,v)/2-mu/radius;
            if energy >= 0
                ap = Inf;
            else
                a = -mu/(2*energy);
                ap = a*(1+eccentricity)-world.Radius;
            end
        end

        function [target,throttle] = ascentGuidance(obj)
            % Demonstration assist: finite torque, finite burns, no state edits.
            s = obj.State;
            if s.stage == 1 && s.fuel(1) <= 1e-6 && s.phase == "flight"
                obj.separateStage();
                obj.igniteEngine();
                s = obj.State;
            end
            up = s.r/norm(s.r);
            local = msp.WorldSurface.localBasis(s.r,obj.World,s.t);
            east = local(:,1);
            altitude = norm(s.r)-obj.World.Radius;
            [ap,pe] = obj.apsides();
            goal = obj.World.TargetAltitude;
            radialSpeed = dot(s.v,up);
            horizontal = s.v-radialSpeed*up;
            if norm(horizontal) > 10, east = horizontal/norm(horizontal); end
            throttle = 1;
            if s.orbitAchieved || pe >= obj.World.AtmosphereHeight+1500
                throttle = 0;
                obj.State.guidancePhase = "orbit";
                direction = east;
            elseif obj.State.guidancePhase == "circularize"
                % Cancel vertical speed while accelerating tangentially.
                desiredVertical = 0.03*(goal-altitude);
                pitch = max(-0.25,min(0.25,(desiredVertical-radialSpeed)/350));
                direction = cos(pitch)*east+sin(pitch)*up;
                orbitalSpeed = sqrt(obj.World.Mu/norm(s.r));
                throttle = max(0,min(1,(orbitalSpeed-norm(horizontal))/100));
            elseif ap >= goal && isfinite(ap)
                throttle = 0;
                obj.State.guidancePhase = "coast";
                direction = east;
                if radialSpeed < 80 && altitude > obj.World.AtmosphereHeight+2000
                    obj.State.guidancePhase = "circularize";
                end
            else
                % Gradual launch turn; preserve sufficient vertical clearance.
                turn = max(0,min(1,(altitude-1500)/35000));
                pitch = (90-70*turn)*pi/180;
                direction = cos(pitch)*east+sin(pitch)*up;
                if obj.State.guidancePhase == "coast"
                    direction = east;
                    if radialSpeed < 80 && altitude > obj.World.AtmosphereHeight+2000
                        obj.State.guidancePhase = "circularize";
                    end
                    throttle = 0;
                end
            end
            target = obj.pointingQuaternion(direction);
        end

        function contactGround(obj,old,h,hit)
            r1 = obj.State.r; v1 = obj.State.v;
            d = r1-old.r;
            a = dot(d,d); b = 2*dot(old.r,d);
            c = dot(old.r,old.r)-obj.World.Radius^2;
            fraction = 1;
            if a > 0
                disc = max(0,b^2-4*a*c);
                roots = [(-b-sqrt(disc))/(2*a),(-b+sqrt(disc))/(2*a)];
                candidates = roots(roots >= 0 & roots <= 1);
                if ~isempty(candidates), fraction = min(candidates); end
            end
            r = old.r+fraction*d;
            if nargin>3
                fraction=hit.Fraction; r=old.r+fraction*d;
                environment=msp.GravityModel.environment(obj.World,old.t+fraction*h,r,hit.BodyId);
                normal=environment.RelativePosition/norm(environment.RelativePosition);
                r=environment.Position+environment.World.Radius*normal;
                environment=msp.GravityModel.environment(obj.World,old.t+fraction*h,r,hit.BodyId);
                groundVelocity=environment.AirVelocity;
                surfaceWorld=environment.World; surfacePosition=environment.RelativePosition;
                obj.State.contactBodyId=hit.BodyId;
            else
                r = obj.World.Radius*r/norm(r); normal=r/norm(r);
                groundVelocity=obj.airVelocity(r); surfaceWorld=obj.World; surfacePosition=r;
                obj.State.contactBodyId="home";
                if isfield(obj.World,'BodyId'), obj.State.contactBodyId=obj.World.BodyId; end
            end
            v = old.v+fraction*(v1-old.v);
            impactSpeed = norm(v-groundVelocity);
            obj.State.fuel = old.fuel+fraction*(obj.State.fuel-old.fuel);
            obj.State.rcsFuel = old.rcsFuel+fraction*(obj.State.rcsFuel-old.rcsFuel);
            obj.State.engineDeltaV = old.engineDeltaV+fraction*(obj.State.engineDeltaV-old.engineDeltaV);
            obj.State.chuteFraction = old.chuteFraction+fraction*(obj.State.chuteFraction-old.chuteFraction);
            qFinal = obj.State.q;
            if dot(qFinal,old.q) < 0, qFinal = -qFinal; end
            obj.State.q = obj.normalizeQuaternion(old.q+fraction*(qFinal-old.q));
            axis = obj.rotateVector(obj.State.q,[0;0;1]);
            speedLimit=9; tiltLimit=35; horizontalLimit=Inf;
            if old.stage==2 && isfield(obj.Craft,'Lander')
                speedLimit=obj.Craft.Lander.MaxTouchdownSpeed;
                tiltLimit=obj.Craft.Lander.MaxTiltDeg;
                horizontalLimit=obj.Craft.Lander.MaxHorizontalSpeed;
            end
            upright = dot(axis,normal) >= cosd(tiltLimit);
            relativeVelocity=v-groundVelocity;
            horizontalSpeed=norm(relativeVelocity-dot(relativeVelocity,normal)*normal);
            obj.State.r = r;
            obj.State.v = groundVelocity;
            obj.State.t = old.t+fraction*h;
            obj.State.impactSpeed = impactSpeed;
            obj.State.throttle = 0;
            obj.State.omega = zeros(3,1);
            obj.State.referenceBodyId=obj.State.contactBodyId;
            if impactSpeed <= speedLimit && horizontalSpeed<=horizontalLimit && (upright || obj.State.chute)
                obj.State.phase = "landed";
                surface = msp.WorldSurface.sample(surfacePosition,surfaceWorld,obj.State.t);
                recovery = "安全着陆";
                if surface=="ocean", recovery="安全溅落"; end
                if surface=="ice", recovery="冰原着陆"; end
                obj.State.message = recovery+string(sprintf('，接触速度 %.1f m/s。',impactSpeed));
            else
                obj.State.phase = "crashed";
                obj.State.message = string(sprintf('飞行器坠毁，接地速度 %.1f m/s。',impactSpeed));
            end
            if nargin>3 && hit.BodyId~=obj.World.BodyId
                obj.State.message=environment.World.Name+"："+obj.State.message;
            end
        end

        function q = pointingQuaternion(obj,direction,time,world)
            % Body Z points at direction; roll uses the body's north pole.
            if nargin<3, time = obj.State.t; end
            if nargin<4, world=obj.World; end
            R = msp.WorldSurface.localBasis(direction,world,time);
            traceValue = trace(R);
            if traceValue > 0
                s = sqrt(1+traceValue)*2;
                q = [s/4;(R(3,2)-R(2,3))/s;(R(1,3)-R(3,1))/s;(R(2,1)-R(1,2))/s];
            else
                [~,i] = max(diag(R));
                j = mod(i,3)+1; k = mod(j,3)+1;
                s = sqrt(max(0,1+R(i,i)-R(j,j)-R(k,k)))*2;
                xyz = zeros(3,1);
                xyz(i) = s/4;
                xyz(j) = (R(j,i)+R(i,j))/s;
                xyz(k) = (R(k,i)+R(i,k))/s;
                q = [(R(k,j)-R(j,k))/s;xyz];
            end
            q = q/norm(q);
        end
    end

    methods (Static, Access = private)
        function tf = validScalar(x)
            tf = isnumeric(x) && isreal(x) && isscalar(x) && isfinite(x);
        end

        function world = validateWorld(input)
            if isfield(input,'System')
                system = msp.WorldDefinition.validate(input.System);
                world = msp.WorldDefinition.flightWorld(system);
                % A save cannot carry a second, conflicting home-body truth.
                for name = ["Radius","Mu","AtmosphereHeight","SeaLevelDensity", ...
                        "ScaleHeight","RotationRate","TargetAltitude"]
                    if isfield(input,name) && ~isequal(input.(name),world.(name))
                        error('msp:InvalidWorld','Derived world parameter %s conflicts with the world definition.',name);
                    end
                end
                return;
            end
            world = msp.defaultWorld();
            fields = fieldnames(input);
            for k = 1:numel(fields), world.(fields{k}) = input.(fields{k}); end
            positive = ["Radius","Mu","ScaleHeight","TargetAltitude"];
            nonnegative = ["AtmosphereHeight","SeaLevelDensity","RotationRate"];
            for name = [positive nonnegative]
                if ~msp.Simulation.validScalar(world.(name)) || world.(name) < 0 || ...
                        (ismember(name,positive) && world.(name) == 0)
                    error('msp:InvalidWorld','Invalid world parameter %s.',name);
                end
            end
            if ~(ischar(world.Name) && isrow(world.Name)) && ...
                    ~(isstring(world.Name) && isscalar(world.Name))
                error('msp:InvalidWorld','World Name must be text.');
            end
            world.Name = string(world.Name);
            % UI edits may carry an old fixed target into a deeper atmosphere.
            % Keep the demonstration orbit above the configured atmosphere.
            if ~isfield(world,'System')
                world.TargetAltitude = max(world.TargetAltitude, ...
                    world.AtmosphereHeight+max(10000,0.05*world.Radius));
            end
        end

        function craft = validateCraft(input)
            craft = struct('PayloadMass',500,'Fuel1',5000,'Fuel2',1400, ...
                'Dry1',600,'Dry2',220,'Thrust1',110000,'Thrust2',25000, ...
                'Isp1',260,'Isp2',320,'Area',3.1,'DragCoefficient',0.3, ...
                'ChuteArea',180,'ControlTorque',16000,'WheelTorque',40, ...
                'RCSTorque',640,'GimbalAngle',3,'RCSIsp',220,'RCSFuel',12);
            fields = fieldnames(input);
            for k = 1:numel(fields), craft.(fields{k}) = input.(fields{k}); end
            required = fieldnames(struct('PayloadMass',0,'Fuel1',0,'Fuel2',0, ...
                'Dry1',0,'Dry2',0,'Thrust1',0,'Thrust2',0,'Isp1',0,'Isp2',0, ...
                'Area',0,'DragCoefficient',0,'ChuteArea',0,'ControlTorque',0, ...
                'WheelTorque',0,'RCSTorque',0,'GimbalAngle',0,'RCSIsp',0,'RCSFuel',0));
            for k = 1:numel(required)
                value = craft.(required{k});
                allowZero = ismember(required{k},{'Fuel1','Fuel2','Thrust1','Thrust2','DragCoefficient','ControlTorque', ...
                    'WheelTorque','RCSTorque','GimbalAngle','RCSFuel'});
                if ~msp.Simulation.validScalar(value) || value < 0 || (~allowZero && value == 0)
                    error('msp:InvalidCraft','Invalid craft parameter %s.',required{k});
                end
            end
            if craft.GimbalAngle >= 90
                error('msp:InvalidCraft','Gimbal angle must be less than 90 degrees.');
            end
            if isfield(craft,'Lander'), craft.Lander=msp.LandingModule.validate(craft.Lander); end
            if isfield(craft,'Fairing'), craft.Fairing=msp.PayloadFairing.validate(craft.Fairing); end
            if isfield(craft,'Lander') && isfield(craft,'Fairing') && ...
                    (craft.Fairing.Height<craft.Lander.Height+1 || craft.Fairing.Radius<.58*craft.Lander.LegSpan)
                error('msp:InvalidFairing','整流罩必须完整包住着陆器舱体和支腿。');
            end
        end

        function q = normalizeQuaternion(q)
            q = q/norm(q);
        end

        function acceleration = angularDerivative(omega,inertia,torque)
            acceleration = (torque-cross(omega,inertia.*omega))./inertia;
        end

        function q = multiplyQuaternion(a,b)
            q = [a(1)*b(1)-dot(a(2:4),b(2:4)); ...
                a(1)*b(2:4)+b(1)*a(2:4)+cross(a(2:4),b(2:4))];
        end

        function q = conjugate(q)
            q(2:4) = -q(2:4);
        end

        function v = rotateVector(q,v)
            t = 2*cross(q(2:4),v);
            v = v+q(1)*t+cross(q(2:4),t);
        end
    end
end
