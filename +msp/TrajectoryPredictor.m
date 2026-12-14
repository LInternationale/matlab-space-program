classdef TrajectoryPredictor
    %TRAJECTORYPREDICTOR Numerical, read-only coast in the home-centred frame.
    % All forces use GravityModel, including the accelerating-origin term.
    % Adaptive Dormand-Prince 5(4) steps are independent of plotted samples.
    % Moving-body boundary roots use cubic relative position within every
    % accepted step, so an encounter cannot hide between output samples.
    methods (Static)
        function trace=propagate(world,time,position,velocity,duration,options)
            if nargin<6, options=struct(); end
            settings=msp.TrajectoryPredictor.settings(options);
            msp.TrajectoryPredictor.checkState(time,position,velocity,duration);
            state=double([position(:);velocity(:)]);
            finish=time+duration;
            times=time+linspace(0,duration,settings.Samples);
            values=zeros(6,numel(times)); values(:,1)=state; next=2;
            segments=struct('Time',{},'Step',{},'Fraction',{},'Coefficients',{});
            [centres,speeds,bodies]=msp.TrajectoryPredictor.bodiesAt(world,time);
            [event,~]=msp.TrajectoryPredictor.initialEvent(state(1:3),centres,bodies,time,settings.Boundary);
            if event.Kind~="none" || duration==0
                if event.Kind~="none", event.Velocity=state(4:6); end
                trace=msp.TrajectoryPredictor.pack(time,state,event,0,0,finish,segments);
                return;
            end
            step=min(settings.MaxStep,max(.01,duration/64));
            first=msp.TrajectoryPredictor.derivative(world,time,state);
            accepted=0; rejected=0;
            while time<finish
                if accepted+rejected>=settings.MaxSteps
                    error('msp:PredictionLimit','轨道预测需要更多积分步，请缩短预测时间。');
                end
                safeStep=msp.TrajectoryPredictor.encounterStep(state,centres,speeds,bodies);
                step=min([step,settings.MaxStep,safeStep,finish-time]);
                if step<=32*eps(max(1,abs(time)))
                    error('msp:PredictionLimit','轨道预测接近奇异状态，无法继续。');
                end
                [candidate,last,errorEstimate,stages]=msp.TrajectoryPredictor.rkStep(world,time,state,step,first);
                scale=settings.AbsTol+settings.RelTol*max(abs(state),abs(candidate));
                ratio=max(abs(errorEstimate)./scale);
                if ~isfinite(ratio)
                    error('msp:PredictionLimit','轨道预测出现无效的数值状态。');
                end
                factor=min(4,max(.2,.9*max(ratio,1e-12)^(-.2)));
                if ratio>1
                    step=step*factor; rejected=rejected+1; continue;
                end
                accepted=accepted+1;
                nextTime=time+step;
                [nextCentres,nextSpeeds]=msp.TrajectoryPredictor.bodiesAt(world,nextTime);
                coefficients=msp.TrajectoryPredictor.hermite(state,candidate,first,last,step);
                [event,fraction]=msp.TrajectoryPredictor.crossing(coefficients,step,centres,speeds, ...
                    nextCentres,nextSpeeds,bodies,time,settings.Boundary);
                terminalTime=nextTime;
                if event.Kind~="none", terminalTime=event.Time; end
                if settings.DenseOutput
                    segments(end+1)=struct('Time',time,'Step',step,'Fraction',fraction, ...
                        'Coefficients',msp.TrajectoryPredictor.continuousExtension(state,stages,step)); %#ok<AGROW>
                end
                while next<=numel(times) && times(next)<=terminalTime+8*eps(max(1,abs(terminalTime)))
                    theta=max(0,min(fraction,(times(next)-time)/step));
                    values(:,next)=msp.TrajectoryPredictor.interpolate(coefficients,theta);
                    next=next+1;
                end
                if event.Kind~="none"
                    terminal=msp.TrajectoryPredictor.interpolate(coefficients,fraction);
                    event.Position=terminal(1:3); event.Velocity=terminal(4:6);
                    times=times(1:next-1); values=values(:,1:next-1);
                    if abs(times(end)-terminalTime)<=8*eps(max(1,abs(terminalTime)))
                        times(end)=terminalTime; values(:,end)=terminal;
                    else
                        trace=msp.TrajectoryPredictor.pack([times terminalTime],[values terminal], ...
                            event,accepted,rejected,finish,segments);
                        return;
                    end
                    trace=msp.TrajectoryPredictor.pack(times,values,event,accepted,rejected,finish,segments);
                    return;
                end
                state=candidate; time=nextTime; first=last;
                centres=nextCentres; speeds=nextSpeeds; step=step*factor;
            end
            % Store the integrated endpoint exactly, not its interpolant.
            values(:,end)=state;
            trace=msp.TrajectoryPredictor.pack(times,values,event,accepted,rejected,finish,segments);
        end

        function duration=horizon(world,position,velocity)
            radius=norm(position); energy=dot(velocity,velocity)/2-world.Mu/radius;
            duration=21600;
            if energy<0
                axis=-world.Mu/(2*energy);
                duration=min(21600,max(600,2*pi*sqrt(axis^3/world.Mu)));
            end
        end

        function event=boundaryAt(world,time,position,boundary)
            if nargin<4, boundary="atmosphere"; end
            [centres,~,bodies]=msp.TrajectoryPredictor.bodiesAt(world,time);
            [event,~]=msp.TrajectoryPredictor.initialEvent(position(:),centres,bodies,time,string(boundary));
        end
    end

    methods (Static,Access=private)
        function result=pack(times,values,event,accepted,rejected,requestedEnd,segments)
            result=struct('Times',times,'Positions',values(1:3,:), ...
                'Velocities',values(4:6,:),'Event',event,'Truncated',event.Kind~="none", ...
                'AcceptedSteps',accepted,'RejectedSteps',rejected, ...
                'RequestedEnd',requestedEnd,'EndTime',times(end), ...
                'EndPosition',values(1:3,end),'EndVelocity',values(4:6,end), ...
                'Segments',segments);
        end

        function settings=settings(options)
            settings=struct('Boundary',"atmosphere",'Samples',321,'MaxStep',30, ...
                'RelTol',1e-8,'AbsTol',[.02;.02;.02;1e-5;1e-5;1e-5],'MaxSteps',20000, ...
                'DenseOutput',false);
            if ~isstruct(options) || ~isscalar(options)
                error('msp:InvalidPrediction','Prediction options must be a scalar struct.');
            end
            fields=fieldnames(options);
            for k=1:numel(fields)
                if ~isfield(settings,fields{k}), error('msp:InvalidPrediction','Unknown prediction option: %s.',fields{k}); end
                settings.(fields{k})=options.(fields{k});
            end
            if ~(ischar(settings.Boundary) || (isstring(settings.Boundary) && isscalar(settings.Boundary))) || ...
                    ~ismember(string(settings.Boundary),["none","surface","atmosphere"])
                error('msp:InvalidPrediction','Boundary must be none, surface or atmosphere.');
            end
            settings.Boundary=string(settings.Boundary);
            if ~islogical(settings.DenseOutput) || ~isscalar(settings.DenseOutput)
                error('msp:InvalidPrediction','DenseOutput must be a logical scalar.');
            end
            for field=["Samples","MaxStep","RelTol","MaxSteps"]
                value=settings.(field);
                if ~msp.TrajectoryPredictor.finiteScalar(value) || value<=0
                    error('msp:InvalidPrediction','%s must be a positive finite scalar.',field);
                end
            end
            if settings.Samples<2 || settings.Samples>2001 || fix(settings.Samples)~=settings.Samples || ...
                    settings.MaxSteps>100000 || fix(settings.MaxSteps)~=settings.MaxSteps || ...
                    settings.MaxStep>600 || settings.RelTol>1e-2 || settings.RelTol<1e-13
                error('msp:InvalidPrediction','Prediction sampling or accuracy is out of range.');
            end
            tolerance=settings.AbsTol;
            if ~isnumeric(tolerance) || ~isreal(tolerance) || ...
                    ~(isscalar(tolerance) || numel(tolerance)==6) || any(~isfinite(tolerance(:))) || any(tolerance(:)<=0)
                error('msp:InvalidPrediction','AbsTol must contain one or six positive finite numbers.');
            end
            settings.AbsTol=tolerance(:);
        end

        function checkState(time,position,velocity,duration)
            if ~msp.TrajectoryPredictor.finiteScalar(time) || ~msp.TrajectoryPredictor.finiteScalar(duration) || ...
                    duration<0 || duration>7*86400 || ~isnumeric(position) || ~isnumeric(velocity) || ...
                    ~isreal(position) || ~isreal(velocity) || numel(position)~=3 || numel(velocity)~=3 || ...
                    any(~isfinite([position(:);velocity(:)])) || norm(position)==0 || ~isfinite(time+duration)
                error('msp:InvalidPrediction','Invalid numerical trajectory initial state.');
            end
        end

        function value=finiteScalar(value)
            value=isnumeric(value) && isreal(value) && isscalar(value) && isfinite(value);
        end

        function derivative=derivative(world,time,state)
            derivative=[state(4:6);msp.GravityModel.acceleration(world,time,state(1:3))];
        end

        function [candidate,last,errorEstimate,k]=rkStep(world,time,state,h,first)
            % Dormand-Prince 5(4) tableau (1980); coefficient cross-check:
            % https://github.com/scipy/scipy/blob/main/scipy/integrate/_ivp/rk.py
            k=zeros(6,7); k(:,1)=first;
            k(:,2)=msp.TrajectoryPredictor.derivative(world,time+h/5,state+h*k(:,1)/5);
            k(:,3)=msp.TrajectoryPredictor.derivative(world,time+3*h/10,state+h*(3*k(:,1)/40+9*k(:,2)/40));
            k(:,4)=msp.TrajectoryPredictor.derivative(world,time+4*h/5,state+h*(44*k(:,1)/45-56*k(:,2)/15+32*k(:,3)/9));
            k(:,5)=msp.TrajectoryPredictor.derivative(world,time+8*h/9,state+h*(19372*k(:,1)/6561-25360*k(:,2)/2187+64448*k(:,3)/6561-212*k(:,4)/729));
            k(:,6)=msp.TrajectoryPredictor.derivative(world,time+h,state+h*(9017*k(:,1)/3168-355*k(:,2)/33+46732*k(:,3)/5247+49*k(:,4)/176-5103*k(:,5)/18656));
            candidate=state+h*(35*k(:,1)/384+500*k(:,3)/1113+125*k(:,4)/192-2187*k(:,5)/6784+11*k(:,6)/84);
            last=msp.TrajectoryPredictor.derivative(world,time+h,candidate); k(:,7)=last;
            errorEstimate=h*k*[-71/57600;0;71/16695;-71/1920;17253/339200;-22/525;1/40];
        end

        function coefficients=continuousExtension(initial,stages,h)
            % Shampine's quartic continuous extension for Dormand-Prince
            % 5(4), using the seven stages already evaluated for this step.
            % Coefficient cross-check: scipy.integrate._ivp.rk.RK45.P
            % https://github.com/scipy/scipy/blob/main/scipy/integrate/_ivp/rk.py
            weights=[1,-8048581381/2820520608,8663915743/2820520608,-12715105075/11282082432; ...
                0,0,0,0; ...
                0,131558114200/32700410799,-68118460800/10900136933,87487479700/32700410799; ...
                0,-1754552775/470086768,14199869525/1410260304,-10690763975/1880347072; ...
                0,127303824393/49829197408,-318862633887/49829197408,701980252875/199316789632; ...
                0,-282668133/205662961,2019193451/616988883,-1453857185/822651844; ...
                0,40617522/29380423,-110615467/29380423,69997945/29380423];
            coefficients=[initial,h*(stages*weights)];
        end

        function [centres,speeds,bodies]=bodiesAt(world,time)
            if msp.GravityModel.isNBody(world)
                [positions,velocities]=msp.NBodyEphemeris.stateAt(world.System,time);
                bodies=world.System.Bodies;
                home=find(string({bodies.Id})==world.BodyId,1);
                centres=positions-positions(:,home);
                speeds=velocities-velocities(:,home);
            elseif isfield(world,'System')
                states=msp.CelestialEphemeris.stateAt(world.System,time);
                bodies=world.System.Bodies;
                ids=string({states.Id}); home=find(ids==world.BodyId,1);
                centres=[states.Position]-states(home).Position;
                speeds=[states.Velocity]-states(home).Velocity;
            else
                bodies=struct('Id',"home",'Name',world.Name,'Radius',world.Radius, ...
                    'Mu',world.Mu,'Atmosphere',struct('Height',world.AtmosphereHeight));
                centres=zeros(3,1); speeds=zeros(3,1);
            end
        end

        function step=encounterStep(state,centres,speeds,bodies)
            relative=state(1:3)-centres; distances=vecnorm(relative,2,1);
            speed=vecnorm(state(4:6)-speeds,2,1);
            mu=[bodies.Mu];
            step=min([.15*distances./max(speed,1e-12),.15*sqrt(distances.^3./mu)]);
        end

        function coefficients=hermite(initial,final,first,last,h)
            delta=final-initial;
            coefficients=[initial,h*first,3*delta-h*(2*first+last),-2*delta+h*(first+last)];
        end

        function value=interpolate(coefficients,theta)
            value=((coefficients(:,4)*theta+coefficients(:,3))*theta+coefficients(:,2))*theta+coefficients(:,1);
        end

        function [event,index]=initialEvent(position,centres,bodies,time,boundary)
            event=msp.TrajectoryPredictor.noEvent(); index=[];
            if boundary=="none", return; end
            for k=1:numel(bodies)
                [radius,kind]=msp.TrajectoryPredictor.boundary(bodies(k),boundary);
                distance=norm(position-centres(:,k));
                if distance<=radius+1e-6
                    if distance<=bodies(k).Radius, kind="surface"; end
                    event=struct('BodyId',string(bodies(k).Id),'BodyName',string(bodies(k).Name), ...
                        'Kind',kind,'Time',time,'Position',position,'Velocity',zeros(3,1));
                    index=k; return;
                end
            end
        end

        function [event,fraction]=crossing(craft,h,p0,v0,p1,v1,bodies,time,boundary)
            event=msp.TrajectoryPredictor.noEvent(); fraction=1;
            if boundary=="none", return; end
            for k=1:numel(bodies)
                [radius,kind]=msp.TrajectoryPredictor.boundary(bodies(k),boundary);
                body=msp.TrajectoryPredictor.hermite(p0(:,k),p1(:,k),v0(:,k),v1(:,k),h);
                relative=(craft(1:3,:)-body)/radius;
                % Far bodies cannot cross this step: a polynomial root solve
                % is only needed when the relative path's control hull is near.
                movement=sum(vecnorm(relative(:,2:4),2,1));
                if norm(relative(:,1))-movement>1+1e-10, continue; end
                polynomial=zeros(1,7);
                for axis=1:3, polynomial=polynomial+conv(relative(axis,:),relative(axis,:)); end
                polynomial(1)=polynomial(1)-1;
                rootsHere=roots(fliplr(polynomial));
                possible=real(rootsHere(abs(imag(rootsHere))<1e-7));
                possible=possible(possible>0 & possible<=fraction+1e-10);
                if isempty(possible), continue; end
                theta=max(0,min(fraction,min(possible)));
                fraction=theta;
                event=struct('BodyId',string(bodies(k).Id),'BodyName',string(bodies(k).Name), ...
                    'Kind',kind,'Time',time+h*theta,'Position',zeros(3,1),'Velocity',zeros(3,1));
            end
        end

        function [radius,kind]=boundary(body,mode)
            radius=body.Radius; kind="surface";
            if mode=="atmosphere" && body.Atmosphere.Height>0
                radius=radius+body.Atmosphere.Height; kind="atmosphere";
            end
        end

        function event=noEvent()
            event=struct('BodyId',"",'BodyName',"",'Kind',"none",'Time',NaN, ...
                'Position',zeros(3,1),'Velocity',zeros(3,1));
        end
    end
end
