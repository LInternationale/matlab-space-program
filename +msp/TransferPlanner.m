classdef TransferPlanner
    %TRANSFERPLANNER Hohmann estimates, 3-D Lambert seeds and N-body shooting.
    % Only planned impulses are produced. No simulation state is modified.
    methods (Static)
        function estimate=hohmann(mu,startRadius,targetRadius)
            values=[mu startRadius targetRadius];
            if ~isnumeric(values) || ~isreal(values) || numel(values)~=3 || ...
                    any(~isfinite(values)) || any(values<=0)
                error('msp:InvalidTransfer','Hohmann gravity and orbit radii must be finite positive scalars.');
            end
            axis=(startRadius+targetRadius)/2;
            time=pi*sqrt(axis^3/mu);
            departure=sqrt(mu*(2/startRadius-1/axis))-sqrt(mu/startRadius);
            arrival=sqrt(mu/targetRadius)-sqrt(mu*(2/targetRadius-1/axis));
            estimate=struct('Time',time,'DepartureDV',departure,'ArrivalDV',arrival, ...
                'TotalDV',abs(departure)+abs(arrival), ...
                'PhaseAngleDeg',mod(180-rad2deg(sqrt(mu/targetRadius^3)*time)+180,360)-180, ...
                'StartRadius',startRadius,'TargetRadius',targetRadius);
        end

        function velocity=retarget(world,departure,position,initialVelocity,arrival,targetPosition,targetVelocity)
            % The actual finite burn ends slightly off the planned trajectory.
            % Recover the arrival position without assuming its final velocity.
            duration=arrival-departure;
            guess=[initialVelocity;targetVelocity];
            [x,converged]=msp.TransferPlanner.matchBoundary(world,departure,position, ...
                duration,guess,@terminal,[.005 .005 .005 .02 .02 .02],400);
            if ~converged, error('msp:TransferUnavailable','多体中途校正未能匹配抵达轨迹。'); end
            velocity=x(1:3);
            function [time,state]=terminal(u)
                time=arrival; state=[targetPosition;u(4:6)];
            end
        end

        function result=generate(snapshot,targetId,targetPeriapsisAltitude)
            result=msp.TransferPlanner.emptyResult(snapshot,targetId);
            [context,reason]=msp.TransferPlanner.context(snapshot,targetId,targetPeriapsisAltitude);
            if reason~="", result.Status=reason; return; end
            result.TargetName=string(context.Target.Name);
            result.Hohmann=msp.TransferPlanner.hohmann(context.Parent.Mu, ...
                norm(context.RelativePosition),context.TargetOrbitRadius);
            result.TargetPeriapsisAltitude=targetPeriapsisAltitude;
            % A bounded coarse search uses only ephemeris queries and two-body
            % Lambert solves. Real N-body propagation is reserved for finalists.
            waitLimit=min(msp.ManeuverPlanner.MaximumDelay, ...
                max(2*context.ParkingPeriod,.5*context.TargetPeriod));
            waitLimit=max(60,waitLimit);
            departureTimes=linspace(0,waitLimit,65);
            flightTimes=result.Hohmann.Time*[.75 .9 1 1.15 1.35];
            candidates=struct([]); count=0;
            for departure=departureTimes
                for duration=flightTimes
                    candidate=msp.TransferPlanner.seed(context,departure,duration);
                    if ~isempty(candidate)
                        count=count+1;
                        if isempty(candidates), candidates=candidate; else, candidates(end+1)=candidate; end %#ok<AGROW>
                    end
                end
            end
            result.Search.CoarseCandidates=count;
            if isempty(candidates)
                result.Status="当前轨道没有找到可用的三维转移初解。"; return;
            end
            [~,order]=sort([candidates.Score]); candidates=candidates(order);
            refined=struct([]);
            options=optimset('Display','off','MaxIter',45,'MaxFunEvals',110,'TolX',1e-5,'TolFun',.05);
            % Distinct departure windows prevent all finalists collapsing to
            % the same near-collinear Lambert branch.
            selected=[];
            for k=1:numel(candidates)
                if isempty(selected) || all(abs(candidates(k).Delay-[candidates(selected).Delay])>context.ParkingPeriod/6)
                    selected(end+1)=k; %#ok<AGROW>
                end
                if numel(selected)>=4, break; end
            end
            for k=selected
                initial=[candidates(k).Delay/context.ParkingPeriod log(candidates(k).Duration/result.Hohmann.Time)];
                objective=@(x)msp.TransferPlanner.seedCost(context,x,result.Hohmann.Time,waitLimit);
                optimized=fminsearch(objective,initial,options);
                candidate=msp.TransferPlanner.seed(context,optimized(1)*context.ParkingPeriod, ...
                    exp(optimized(2))*result.Hohmann.Time);
                if isempty(candidate), candidate=candidates(k); end
                if isempty(refined), refined=candidate; else, refined(end+1)=candidate; end %#ok<AGROW>
            end
            [~,order]=sort([refined.Score]); refined=refined(order);
            result.Search.RefinedCandidates=numel(refined);
            for k=1:numel(refined)
                candidate=refined(k);
                try
                    coast=msp.TrajectoryPredictor.propagate(context.World,context.Time, ...
                        context.State.r,context.State.v,candidate.Delay,struct('Samples',2));
                    if coast.Event.Kind~="none", continue; end
                    reference=msp.ReferenceFrame.describe(context.World,coast.EndTime, ...
                        coast.EndPosition,coast.EndVelocity,context.Parent.Id);
                    % Rebuild the seed using the actual coast endpoint.
                    candidate=msp.TransferPlanner.endpointSeed(context,coast.EndTime, ...
                        reference.Position,reference.Velocity,candidate.Duration);
                    [velocity,duration,converged,iterations]=msp.TransferPlanner.correct( ...
                        context,coast.EndTime,coast.EndPosition,candidate);
                    result.Search.NumericalCandidates=result.Search.NumericalCandidates+1;
                    result.Search.CorrectionIterations=result.Search.CorrectionIterations+iterations;
                    if ~converged, continue; end
                    [basis,valid]=msp.NavigationFrame.basis(reference.Position,reference.Velocity);
                    if ~all(valid), continue; end
                    components=basis'*(velocity-coast.EndVelocity);
                    if any(abs(components)>msp.ManeuverPlanner.componentLimit(context.World)), continue; end
                    plan=msp.ManeuverPlanner.create(snapshot,coast.EndTime-context.Time,components);
                    transferEnd=coast.EndTime+duration;
                    target=msp.TransferPlanner.targetState(context,transferEnd);
                    relativeSpeed=norm(candidate.FinalVelocity-target.Velocity);
                    regions=msp.ReferenceFrame.regions(context.World,transferEnd);
                    soi=regions(string({regions.Id})==string(context.Target.Id)).Radius;
                    tail=max(600,min(7200,2*soi/max(50,relativeSpeed)));
                    horizon=transferEnd-context.Time+tail;
                    encounter=msp.EncounterPredictor.analyze(snapshot,context.Target.Id,plan,horizon, ...
                        struct('MaxStep',min(600,max(30,duration/500))));
                    if ~encounter.HasEncounter || ~encounter.Closest.IsPeriapsis || ...
                            encounter.Closest.Altitude<context.Target.Atmosphere.Height+500 || ...
                            abs(encounter.Closest.Altitude-targetPeriapsisAltitude)>max(2000,.1*targetPeriapsisAltitude)
                        continue;
                    end
                    result.Success=true; result.Status="已找到转移窗口；可创建出发节点。";
                    result.DepartureEpoch=plan.Epoch; result.ArrivalEpoch=encounter.Closest.Time;
                    result.TransferSeconds=encounter.Closest.Time-plan.Epoch;
                    result.Components=components; result.DepartureDV=norm(plan.DeltaVelocity);
                    result.Plan=plan; result.Encounter=encounter;
                    return;
                catch exception
                    result.Search.LastFailure=string(exception.message);
                end
            end
            result.Status="本轮搜索没有找到安全交会轨迹；可调整目标近点高度或先改变停泊轨道。";
        end
    end
    methods (Static,Access=private)
        function result=emptyResult(snapshot,targetId)
            result=struct('Success',false,'Status',"",'TargetId',string(targetId), ...
                'TargetName',string(targetId),'SourceEpoch',snapshot.State.t, ...
                'DepartureEpoch',NaN,'ArrivalEpoch',NaN,'TransferSeconds',NaN, ...
                'TargetPeriapsisAltitude',NaN,'Components',zeros(3,1),'DepartureDV',NaN, ...
                'Hohmann',struct(),'Plan',[],'Encounter',[], ...
                'Search',struct('CoarseCandidates',0,'RefinedCandidates',0, ...
                    'NumericalCandidates',0,'CorrectionIterations',0,'LastFailure',""));
        end

        function [context,reason]=context(snapshot,targetId,altitude)
            context=[]; reason=""; world=snapshot.World; state=snapshot.State;
            if ~isfield(world,'System') || ~msp.GravityModel.isNBody(world)
                reason="卫星转移需要启用多体引力的世界。"; return;
            end
            if ~(ischar(targetId) || (isstring(targetId) && isscalar(targetId)))
                reason="请选择一个目标天体。"; return;
            end
            bodies=world.System.Bodies; ids=string({bodies.Id});
            index=find(ids==string(targetId),1);
            if isempty(index), reason="目标天体不在当前世界中。"; return; end
            target=bodies(index);
            reference=msp.ReferenceFrame.navigation(snapshot);
            if string(target.ParentId)~=reference.Id
                reason="当前可规划从停泊轨道前往参考天体的直属卫星。"; return;
            end
            if ~isnumeric(altitude) || ~isreal(altitude) || ~isscalar(altitude) || ...
                    ~isfinite(altitude) || altitude<target.Atmosphere.Height+500
                reason="目标近点须高于地表与大气边界至少 500 m。"; return;
            end
            parent=bodies(ids==reference.Id);
            orbit=msp.ManeuverPlanner.elements(reference.Position,reference.Velocity,parent.Mu,parent.Radius);
            if string(state.phase)~="flight" || ~isfinite(orbit.Period) || ...
                    orbit.Periapsis<parent.Atmosphere.Height+500 || orbit.Eccentricity>.5
                reason="先建立大气外的稳定停泊轨道，再搜索转移窗口。"; return;
            end
            regions=msp.ReferenceFrame.regions(world,state.t);
            region=regions(ids==string(targetId)); parentRegion=regions(ids==reference.Id);
            targetR=region.Center-parentRegion.Center; targetV=region.Velocity-parentRegion.Velocity;
            targetOrbit=msp.ManeuverPlanner.elements(targetR,targetV,parent.Mu+target.Mu,0);
            if ~isfinite(targetOrbit.Period) || norm(targetR)<=1.25*norm(reference.Position) || ...
                    target.Radius+altitude>=.85*region.Radius
                reason="此目标的轨道或所选近点不适合当前的卫星转移搜索。"; return;
            end
            context=struct('World',world,'State',state,'Time',state.t,'Target',target, ...
                'Parent',parent,'RelativePosition',reference.Position,'RelativeVelocity',reference.Velocity, ...
                'ParkingPeriod',orbit.Period,'TargetPeriod',targetOrbit.Period, ...
                'TargetOrbitRadius',norm(targetR),'PeriapsisRadius',target.Radius+altitude, ...
                'Normal',cross(reference.Position,reference.Velocity));
        end

        function cost=seedCost(context,x,hohmannTime,waitLimit)
            delay=x(1)*context.ParkingPeriod; duration=exp(x(2))*hohmannTime;
            if ~all(isfinite(x)) || delay<0 || delay>waitLimit || ...
                    duration<.55*hohmannTime || duration>1.6*hohmannTime
                cost=1e8+sum(abs(x))*1e5; return;
            end
            candidate=msp.TransferPlanner.seed(context,delay,duration);
            if isempty(candidate), cost=1e8; else, cost=candidate.Score; end
        end

        function candidate=seed(context,delay,duration)
            candidate=[];
            if delay<0 || delay>msp.ManeuverPlanner.MaximumDelay || ~isfinite(duration) || duration<=0 || ...
                    delay+duration>6.5*86400, return; end
            try
                [r,v]=msp.ManeuverPlanner.propagate(context.RelativePosition, ...
                    context.RelativeVelocity,context.Parent.Mu,delay);
                candidate=msp.TransferPlanner.endpointSeed(context,context.Time+delay,r,v,duration);
            catch
                % Degenerate endpoints and non-converging seed branches are
                % expected during a bounded window search, not game errors.
            end
        end

        function candidate=endpointSeed(context,departure,r,v,duration)
            start=msp.TransferPlanner.parentState(context,departure);
            finish=msp.TransferPlanner.parentState(context,departure+duration);
            target=msp.TransferPlanner.targetState(context,departure+duration);
            targetR=target.Position-finish.Position; targetV=target.Velocity-finish.Velocity;
            [~,arrival]=msp.LambertSolver.solve(r,targetR,duration,context.Parent.Mu,context.Normal);
            excess=arrival-targetV;
            normal=cross(targetR,targetV); normal=normal/norm(normal);
            offset=cross(excess,normal);
            if norm(offset)<1e-8, offset=cross(excess,context.Normal); end
            offset=offset/norm(offset);
            [initial,arrival]=msp.LambertSolver.solve(r,targetR+context.PeriapsisRadius*offset, ...
                duration,context.Parent.Mu,context.Normal);
            cost=norm(initial-v);
            candidate=struct('Delay',departure-context.Time,'Duration',duration, ...
                'Velocity',initial+start.Velocity,'FinalVelocity',arrival+finish.Velocity, ...
                'OffsetDirection',offset,'Score',cost+.002*(departure-context.Time));
        end

        function [velocity,duration,converged,iterations]=correct(context,departure,position,candidate)
            if candidate.Duration>86400
                [velocity,duration,converged,iterations]=msp.TransferPlanner.matchArcs(context,departure,position,candidate);
                return;
            end
            unknown=[candidate.Velocity;candidate.Duration]; converged=false;
            baseDuration=candidate.Duration;
            options=struct('Samples',2,'Boundary','none', ...
                'MaxStep',min(600,max(90,baseDuration/500)),'RelTol',2e-8);
            iterations=0;
            for k=1:9
                iterations=k;
                residual=msp.TransferPlanner.residual(context,departure,position,unknown,candidate.OffsetDirection,options);
                if norm(residual(1:3))<30 && abs(residual(4))<10
                    converged=true; break;
                end
                jacobian=zeros(4,4); delta=[.2;.2;.2;.5];
                for j=1:4
                    shifted=unknown; shifted(j)=shifted(j)+delta(j);
                    value=msp.TransferPlanner.residual(context,departure,position,shifted,candidate.OffsetDirection,options);
                    jacobian(:,j)=(value-residual)/delta(j);
                end
                if rcond(jacobian)<1e-10, break; end
                change=-jacobian\residual;
                scale=max([1,norm(change(1:3))/250,abs(change(4))/(.2*baseDuration)]);
                change=change/scale; improved=false;
                for factor=[1 .5 .25 .125]
                    proposal=unknown+factor*change;
                    if proposal(4)<.5*baseDuration || proposal(4)>1.7*baseDuration, continue; end
                    trial=msp.TransferPlanner.residual(context,departure,position,proposal,candidate.OffsetDirection,options);
                    if norm(trial)<norm(residual)
                        unknown=proposal; improved=true; break;
                    end
                end
                if ~improved, break; end
            end
            velocity=unknown(1:3); duration=unknown(4);
        end

        function [velocity,duration,converged,iteration]=matchArcs(context,departure,position,candidate)
            % Long Earth-Moon transfers are ill conditioned when shot through
            % a close lunar flyby. Match forward and backward N-body arcs in
            % deep space, enforcing a transverse velocity at lunar periapsis.
            target=msp.TransferPlanner.targetState(context,departure+candidate.Duration);
            incoming=candidate.FinalVelocity-target.Velocity;
            speed=norm(incoming); approach=incoming/speed;
            impact=candidate.OffsetDirection-dot(candidate.OffsetDirection,approach)*approach;
            impact=impact/norm(impact);
            eccentricity=1+context.PeriapsisRadius*speed^2/context.Target.Mu;
            sine=sqrt(1-eccentricity^-2);
            radial=approach/eccentricity+sine*impact;
            tangent=sine*approach-impact/eccentricity;
            tangentBasis=[tangent cross(radial,tangent)];
            atPeriapsis=sqrt(speed^2+2*context.Target.Mu/context.PeriapsisRadius);
            x=[candidate.Velocity;atPeriapsis;0;candidate.Duration];
            [x,converged,iteration]=msp.TransferPlanner.matchBoundary(context.World,departure,position, ...
                candidate.Duration,x,@terminal,[.005 .005 .005 .02 .02 .5],.15*candidate.Duration);
            velocity=x(1:3); duration=x(6);
            function [time,state]=terminal(u)
                time=departure+u(6); body=msp.TransferPlanner.targetState(context,time);
                state=[body.Position+context.PeriapsisRadius*radial;body.Velocity+tangentBasis*u(4:5)];
            end
        end

        function [x,converged,iteration]=matchBoundary(world,departure,position,duration,x,terminal,steps,lastScale)
            midpoint=departure+.5*duration;
            opts=odeset('RelTol',2e-10,'AbsTol',[.001 .001 .001 1e-6 1e-6 1e-6], ...
                'MaxStep',1200);
            converged=false;
            for iteration=1:12
                left=arc(true,x); right=arc(false,x); residual=left-right;
                if norm(residual(1:3))<12 && norm(residual(4:6))<8
                    converged=true; break;
                end
                J=zeros(6);
                for j=1:6
                    trial=x; trial(j)=trial(j)+steps(j);
                    if j<=3, J(:,j)=(arc(true,trial)-left)/steps(j);
                    else, J(:,j)=(right-arc(false,trial))/steps(j); end
                end
                if rcond(J)<1e-13, break; end
                delta=-(J\residual);
                reduction=max([1,norm(delta(1:3))/250,norm(delta(4:5))/400, ...
                    abs(delta(6))/lastScale]);
                accepted=false;
                for fraction=[1 .5 .25 .125 .0625]
                    trial=x+fraction*delta/reduction;
                    finish=terminal(trial);
                    if finish<=midpoint || finish-departure>7*86400, continue; end
                    if norm(arc(true,trial)-arc(false,trial))<norm(residual)
                        x=trial; accepted=true; break;
                    end
                end
                if ~accepted, break; end
            end
            function endpoint=arc(forward,u)
                if forward
                    t=departure; state=[position;u(1:3)];
                else
                    [t,state]=terminal(u);
                end
                [~,values]=ode113(@(epoch,y)[y(4:6); ...
                    msp.GravityModel.acceleration(world,epoch,y(1:3))], ...
                    [t midpoint],state,opts);
                endpoint=values(end,:).';
                % Convert velocity mismatch to an equivalent position error.
                endpoint(4:6)=endpoint(4:6)*10000;
            end
        end

        function residual=residual(context,departure,position,unknown,direction,options)
            trace=msp.TrajectoryPredictor.propagate(context.World,departure,position,unknown(1:3),unknown(4),options);
            target=msp.TransferPlanner.targetState(context,trace.EndTime);
            relativeR=trace.EndPosition-target.Position; relativeV=trace.EndVelocity-target.Velocity;
            residual=[relativeR-context.PeriapsisRadius*direction;100*dot(relativeV,direction)];
        end

        function state=targetState(context,time)
            frame=msp.ReferenceFrame.describe(context.World,time,zeros(3,1),zeros(3,1),context.Target.Id);
            state=struct('Position',frame.Center,'Velocity',frame.CenterVelocity);
        end

        function state=parentState(context,time)
            frame=msp.ReferenceFrame.describe(context.World,time,zeros(3,1),zeros(3,1),context.Parent.Id);
            state=struct('Position',frame.Center,'Velocity',frame.CenterVelocity);
        end
    end
end
