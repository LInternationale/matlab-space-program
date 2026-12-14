classdef OrbitCurve
    %ORBITCURVE Adaptive display geometry without changing the integrator.
    % Samples retain absolute epochs and the evaluator's original frame.
    % A moving reference is used only for angular resolution and recurrence.
    methods (Static)
        function curve=fromTrace(world,trace,referenceId,options)
            if nargin<4, options=struct(); end
            if nargin<3 || strlength(string(referenceId))==0
                referenceId=msp.ReferenceFrame.homeId(world);
            end
            frame=msp.ReferenceFrame.describe(world,trace.Times(1), ...
                trace.Positions(:,1),trace.Velocities(:,1),referenceId);
            if string(referenceId)==msp.ReferenceFrame.homeId(world)
                options.Reference=@(time)zeros(6,1);
            else
                options.Reference=@(time)msp.OrbitCurve.referenceState(world,time,referenceId);
            end
            options.Mu=frame.World.Mu;
            sampled=msp.OrbitCurve.sample(@(time)msp.OrbitCurve.sampleTrace(trace,time),trace.Times,options);
            curve=trace;
            curve.Times=sampled.Times; curve.Positions=sampled.Positions;
            curve.Velocities=sampled.Velocities; curve.IsPeriodic=sampled.IsPeriodic;
            curve.Period=sampled.Period; curve.DisplayEndTime=sampled.DisplayEndTime;
            curve.SamplingLimited=sampled.SamplingLimited;
            % EndTime/EndPosition/Event/Segments continue to describe the
            % original integration. DisplayEndTime is the end of this curve;
            % downstream display-event consumers must honor that shorter end.
        end

        function curve=sample(evaluate,seedTimes,options)
            % evaluate(t) and optional Reference(t) return scalar-time 6x1
            % [position;velocity]. Mu enables conservative periodic clipping.
            % Provider errors propagate; callers own ephemeris validity ends.
            if nargin<3, options=struct(); end
            settings=msp.OrbitCurve.settings(options);
            if ~isa(evaluate,'function_handle') || ~isnumeric(seedTimes) || ...
                    ~isreal(seedTimes) || isempty(seedTimes) || any(~isfinite(seedTimes(:))) || ...
                    any(diff(seedTimes(:))<0)
                error('msp:InvalidOrbitCurve','An evaluator and nondecreasing finite seed times are required.');
            end
            seedTimes=unique(double(seedTimes(:)'));
            first=seedTimes(1); last=seedTimes(end); periodic=false; period=NaN;
            if settings.DetectPeriod && isfinite(settings.Mu) && last>first
                [~,relative]=msp.OrbitCurve.point(evaluate,settings.Reference,first);
                radius=norm(relative(1:3)); speed=norm(relative(4:6));
                energy=speed^2/2-settings.Mu/max(radius,realmin);
                momentum=cross(relative(1:3),relative(4:6));
                if radius>0 && energy<0 && norm(momentum)>1e-8*radius*max(speed,1)
                    axis=-settings.Mu/(2*energy);
                    estimate=2*pi*sqrt(axis^3/settings.Mu);
                    if isfinite(estimate) && last-first>=.8*estimate
                        % Resolve the first revolution separately so a long
                        % requested horizon does not spend its display budget
                        % drawing many identical turns before closure is found.
                        probeEnd=min(last,first+1.3*estimate);
                        probeTimes=unique([linspace(first,probeEnd,49), ...
                            seedTimes(seedTimes>first & seedTimes<probeEnd)]);
                        probeSettings=settings;
                        probeSettings.MaxSamples=min(settings.MaxSamples,513);
                        probeSettings.RelativeChordTolerance=max(settings.RelativeChordTolerance,.001);
                        probeSettings.MaxAngleDeg=max(settings.MaxAngleDeg,8);
                        probe=msp.OrbitCurve.adaptive(evaluate,probeTimes,probeSettings);
                        [periodic,closure]=msp.OrbitCurve.recurrence(evaluate,probe,relative,estimate,settings);
                        if periodic, last=closure; period=last-first; end
                    end
                end
            end
            times=seedTimes(seedTimes<last);
            times=unique([times,last]);
            sampled=msp.OrbitCurve.adaptive(evaluate,times,settings);
            curve=struct('Times',sampled.Times,'Positions',sampled.Values(1:3,:), ...
                'Velocities',sampled.Values(4:6,:),'IsPeriodic',periodic, ...
                'Period',period,'DisplayEndTime',last,'SamplingLimited',sampled.Limited);
        end

        function values=sampleTrace(trace,times)
            % Accepted RK steps carry Shampine quartic state polynomials.
            % Traces without dense output use position Hermite interpolation;
            % render callers should request DenseOutput for numerical curves.
            if ~isnumeric(times) || ~isreal(times) || any(~isfinite(times(:)))
                error('msp:InvalidOrbitCurve','Trace sample times must be finite.');
            end
            times=double(times(:)'); values=zeros(6,numel(times));
            start=trace.Times(1); finish=trace.Times(end);
            if isfield(trace,'EndTime'), finish=trace.EndTime; end
            tolerance=32*eps(max(1,max(abs([start finish]))));
            if any(times<start-tolerance | times>finish+tolerance)
                error('msp:InvalidOrbitCurve','Requested times lie outside the integrated trace.');
            end
            dense=isfield(trace,'Segments') && ~isempty(trace.Segments);
            if dense, starts=[trace.Segments.Time]; end
            for k=1:numel(times)
                time=max(start,min(finish,times(k)));
                if time==start
                    values(:,k)=[trace.Positions(:,1);trace.Velocities(:,1)];
                elseif time==finish && isfield(trace,'EndPosition')
                    values(:,k)=[trace.EndPosition;trace.EndVelocity];
                elseif dense
                    index=find(starts<=time,1,'last'); segment=trace.Segments(index);
                    theta=max(0,min(segment.Fraction,(time-segment.Time)/segment.Step));
                    coefficients=segment.Coefficients;
                    value=coefficients(:,end);
                    for column=size(coefficients,2)-1:-1:1
                        value=value*theta+coefficients(:,column);
                    end
                    values(:,k)=value;
                else
                    if numel(trace.Times)<2
                        values(:,k)=[trace.Positions(:,1);trace.Velocities(:,1)]; continue;
                    end
                    index=min(numel(trace.Times)-1,find(trace.Times<=time,1,'last'));
                    h=trace.Times(index+1)-trace.Times(index); u=(time-trace.Times(index))/h;
                    r0=trace.Positions(:,index); r1=trace.Positions(:,index+1);
                    v0=trace.Velocities(:,index); v1=trace.Velocities(:,index+1);
                    coefficients=[r0,h*v0,3*(r1-r0)-h*(2*v0+v1),-2*(r1-r0)+h*(v0+v1)];
                    position=((coefficients(:,4)*u+coefficients(:,3))*u+coefficients(:,2))*u+coefficients(:,1);
                    velocity=((3*coefficients(:,4)*u+2*coefficients(:,3))*u+coefficients(:,2))/h;
                    values(:,k)=[position;velocity];
                end
            end
        end
    end

    methods (Static,Access=private)
        function settings=settings(options)
            settings=struct('Reference',@(time)zeros(6,1),'Mu',NaN,'MaxSamples',2001, ...
                'RelativeChordTolerance',3e-4,'MaxAngleDeg',5,'PositionTolerance',5e-4, ...
                'VelocityTolerance',5e-4,'DetectPeriod',true);
            if ~isstruct(options) || ~isscalar(options)
                error('msp:InvalidOrbitCurve','Display options must be a scalar struct.');
            end
            fields=fieldnames(options);
            for k=1:numel(fields)
                if ~isfield(settings,fields{k}), error('msp:InvalidOrbitCurve','Unknown display option: %s.',fields{k}); end
                settings.(fields{k})=options.(fields{k});
            end
            if ~isa(settings.Reference,'function_handle') || ~islogical(settings.DetectPeriod) || ...
                    ~isscalar(settings.DetectPeriod) || ~isnumeric(settings.Mu) || ...
                    ~isreal(settings.Mu) || ~isscalar(settings.Mu) || ...
                    ~(isnan(settings.Mu) || (isfinite(settings.Mu) && settings.Mu>0))
                error('msp:InvalidOrbitCurve','Reference, gravity or closure settings are invalid.');
            end
            for field=["MaxSamples","RelativeChordTolerance","MaxAngleDeg","PositionTolerance","VelocityTolerance"]
                value=settings.(field);
                if ~isnumeric(value) || ~isreal(value) || ~isscalar(value) || ~isfinite(value) || value<=0
                    error('msp:InvalidOrbitCurve','Display tolerances must be positive finite scalars.');
                end
            end
            if settings.MaxSamples<17 || settings.MaxSamples>2001 || fix(settings.MaxSamples)~=settings.MaxSamples || settings.MaxAngleDeg>30
                error('msp:InvalidOrbitCurve','Display sample count or angle tolerance is outside its supported range.');
            end
        end

        function [value,relative]=point(evaluate,reference,time)
            value=evaluate(time); origin=reference(time);
            if ~isnumeric(value) || ~isreal(value) || numel(value)~=6 || any(~isfinite(value(:))) || ...
                    ~isnumeric(origin) || ~isreal(origin) || numel(origin)~=6 || any(~isfinite(origin(:)))
                error('msp:InvalidOrbitCurve','Display evaluators must return finite real six-component states.');
            end
            value=double(value(:)); relative=value-double(origin(:));
        end

        function sampled=adaptive(evaluate,times,settings)
            if numel(times)>min(257,settings.MaxSamples)
                times=times(unique(round(linspace(1,numel(times),min(257,settings.MaxSamples)))));
            end
            [first,relativeFirst]=msp.OrbitCurve.point(evaluate,settings.Reference,times(1));
            if isscalar(times)
                sampled=struct('Times',times,'Values',first,'Relative',relativeFirst,'Limited',false); return;
            end
            intervals=struct([]);
            for k=1:numel(times)-1
                [last,relativeLast]=msp.OrbitCurve.point(evaluate,settings.Reference,times(k+1));
                item=msp.OrbitCurve.interval(evaluate,times(k),times(k+1),first,last,relativeFirst,relativeLast,settings);
                if isempty(intervals), intervals=item; else, intervals(end+1)=item; end %#ok<AGROW>
                first=last; relativeFirst=relativeLast;
            end
            while numel(intervals)+1<settings.MaxSamples
                [error,index]=max([intervals.Score]);
                if error<=1, break; end
                old=intervals(index); middle=(old.Start+old.End)/2;
                if middle<=old.Start || middle>=old.End, intervals(index).Score=0; continue; end
                left=msp.OrbitCurve.interval(evaluate,old.Start,middle,old.First,old.Middle, ...
                    old.RelativeFirst,old.RelativeMiddle,settings,old.Quarter(:,1),old.RelativeQuarter(:,1));
                right=msp.OrbitCurve.interval(evaluate,middle,old.End,old.Middle,old.Last, ...
                    old.RelativeMiddle,old.RelativeLast,settings,old.Quarter(:,2),old.RelativeQuarter(:,2));
                intervals=[intervals(1:index-1),left,right,intervals(index+1:end)];
            end
            sampled=struct('Times',[[intervals.Start],intervals(end).End], ...
                'Values',[[intervals.First],intervals(end).Last], ...
                'Relative',[[intervals.RelativeFirst],intervals(end).RelativeLast], ...
                'Limited',any([intervals.Score]>1));
        end

        function item=interval(evaluate,t0,t1,y0,y1,r0,r1,settings,middle,relativeMiddle)
            h=t1-t0;
            if nargin<10
                [middle,relativeMiddle]=msp.OrbitCurve.point(evaluate,settings.Reference,t0+h/2);
            end
            [quarter1,relative1]=msp.OrbitCurve.point(evaluate,settings.Reference,t0+h/4);
            [quarter3,relative3]=msp.OrbitCurve.point(evaluate,settings.Reference,t0+3*h/4);
            positions=[y0(1:3),quarter1(1:3),middle(1:3),quarter3(1:3),y1(1:3)];
            relative=[r0,relative1,relativeMiddle,relative3,r1];
            radii=vecnorm(relative(1:3,:),2,1); scale=max(1,min(radii));
            chord=y1(1:3)-y0(1:3); square=dot(chord,chord);
            if square>0
                alpha=max(0,min(1,chord'*(positions-y0(1:3))/square));
                deviations=positions-y0(1:3)-chord*alpha;
            else
                deviations=positions-y0(1:3);
            end
            chordError=max(vecnorm(deviations,2,1))/(settings.RelativeChordTolerance*scale);
            unit=relative(1:3,:)./max(radii,realmin);
            turn=sum(acos(max(-1,min(1,sum(unit(:,1:4).*unit(:,2:5),1)))));
            rate=vecnorm(cross(relative(1:3,:),relative(4:6,:),1),2,1)./max(radii.^2,realmin);
            angleError=max(turn,h*max(rate))/deg2rad(settings.MaxAngleDeg);
            item=struct('Start',t0,'End',t1,'First',y0,'Last',y1,'RelativeFirst',r0,'RelativeLast',r1, ...
                'Middle',middle,'RelativeMiddle',relativeMiddle,'Quarter',[quarter1,quarter3], ...
                'RelativeQuarter',[relative1,relative3],'Score',max(chordError,angleError));
        end

        function [closed,time]=recurrence(evaluate,probe,initial,estimate,settings)
            closed=false; time=NaN; first=probe.Times(1);
            if probe.Limited, return; end
            initialR=initial(1:3); initialV=initial(4:6); radius=norm(initialR); speed=norm(initialV);
            normal=cross(initialR,initialV); normal=normal/norm(normal);
            points=probe.Relative(1:3,:); unit=points./max(vecnorm(points,2,1),realmin);
            increments=atan2(normal'*cross(unit(:,1:end-1),unit(:,2:end),1), ...
                sum(unit(:,1:end-1).*unit(:,2:end),1));
            if any(increments<-.02), return; end
            angles=[0 cumsum(increments)];
            index=find(angles>=2*pi-.12,1);
            if isempty(index), return; end
            stop=find(angles>=2*pi+.12,1);
            if isempty(stop), stop=numel(angles); end
            lo=probe.Times(max(1,index-1)); hi=probe.Times(stop);
            objective=@(t)msp.OrbitCurve.recurrenceError(evaluate,settings.Reference,t,initial,radius,speed);
            if hi<=lo, return; end
            options=optimset('Display','off','TolX',max(1e-7,estimate*1e-10),'MaxFunEvals',80);
            interior=fminbnd(objective,lo,hi,options);
            candidates=[lo interior hi]; errors=arrayfun(objective,candidates);
            [~,best]=min(errors); candidate=candidates(best);
            [~,relative]=msp.OrbitCurve.point(evaluate,settings.Reference,candidate);
            previous=find(probe.Times<=candidate,1,'last');
            u=relative(1:3)/norm(relative(1:3));
            angularTravel=angles(previous)+atan2(dot(normal,cross(unit(:,previous),u)),dot(unit(:,previous),u));
            energy=dot(relative(4:6),relative(4:6))/2-settings.Mu/norm(relative(1:3));
            if angularTravel<2*pi-.02 || candidate-first<.5*estimate || energy>=0, return; end
            if norm(relative(1:3)-initialR)<=settings.PositionTolerance*radius && ...
                    norm(relative(4:6)-initialV)<=settings.VelocityTolerance*max(speed,1e-6)
                closed=true; time=candidate;
            end
        end

        function error=recurrenceError(evaluate,reference,time,initial,radius,speed)
            [~,relative]=msp.OrbitCurve.point(evaluate,reference,time);
            error=norm((relative(1:3)-initial(1:3))/radius)^2+ ...
                norm((relative(4:6)-initial(4:6))/max(speed,1e-6))^2;
        end

        function state=referenceState(world,time,id)
            frame=msp.ReferenceFrame.describe(world,time,zeros(3,1),zeros(3,1),id);
            state=[frame.Center;frame.CenterVelocity];
        end
    end
end
