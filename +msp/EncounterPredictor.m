classdef EncounterPredictor
    %ENCOUNTERPREDICTOR Read-only moving-target encounters and insertion costs.
    % Physical paths use all configured gravity. Target-centred energy and
    % insertion estimates are instantaneous osculating two-body quantities.
    % Capture mechanics reference: MIT 16.50, Lecture 4 (planetary arrival).
    methods (Static)
        function result=analyze(snapshot,targetId,plan,duration,options)
            if nargin<3, plan=[]; end
            if nargin<4 || isempty(duration), duration=21600; end
            if nargin<5, options=struct(); end
            if ~isnumeric(duration) || ~isreal(duration) || ~isscalar(duration) || ...
                    ~isfinite(duration) || duration<=0 || duration>7*86400
                error('msp:InvalidEncounter','预测时长须大于 0 且不超过 7 天。');
            end
            s=snapshot.State; world=snapshot.World; targetId=string(targetId);
            msp.EncounterPredictor.target(world,targetId);
            if string(s.phase)~="flight"
                error('msp:EncounterUnavailable','离开发射台后才能预测目标交会。');
            end
            if ~isstruct(options) || ~isscalar(options)
                error('msp:InvalidEncounter','预测选项必须是标量结构。');
            end
            settings=options; settings.DenseOutput=true; settings.Boundary="atmosphere";
            nodeEpoch=NaN; applied=false;
            if isempty(plan)
                trace=msp.TrajectoryPredictor.propagate(world,s.t,s.r,s.v,duration,settings);
            else
                if ~isstruct(plan) || ~isscalar(plan) || ~isfield(plan,'Epoch') || ...
                        ~isfield(plan,'DeltaVelocity') || ~isnumeric(plan.Epoch) || ...
                        ~isreal(plan.Epoch) || ~isscalar(plan.Epoch) || ~isfinite(plan.Epoch) || ...
                        plan.Epoch<s.t || plan.Epoch>s.t+duration || ...
                        ~isnumeric(plan.DeltaVelocity) || ~isreal(plan.DeltaVelocity) || ...
                        numel(plan.DeltaVelocity)~=3 || any(~isfinite(plan.DeltaVelocity(:)))
                    error('msp:InvalidEncounter','机动节点必须位于预测时段内，并具有有限的三维 Δv。');
                end
                nodeEpoch=plan.Epoch;
                before=msp.TrajectoryPredictor.propagate(world,s.t,s.r,s.v,nodeEpoch-s.t,settings);
                trace=before;
                if before.Event.Kind=="none"
                    after=msp.TrajectoryPredictor.propagate(world,nodeEpoch,before.EndPosition, ...
                        before.EndVelocity+plan.DeltaVelocity(:),s.t+duration-nodeEpoch,settings);
                    trace=msp.EncounterPredictor.join(before,after); applied=true;
                end
            end
            metadata=struct('NodeEpoch',nodeEpoch,'PlanApplied',applied,'RequestedDuration',duration);
            result=msp.EncounterPredictor.analyzeTrace(world,s.t,trace,targetId,metadata);
        end

        function result=analyzeTrace(world,sourceEpoch,trace,targetId,metadata)
            % Analyze an already integrated coast or single-node path.
            % No propagation or force evaluation occurs here. DisplayEndTime
            % can restrict a recurring orbit to its first displayed period.
            if nargin<5, metadata=struct(); end
            if ~isnumeric(sourceEpoch) || ~isreal(sourceEpoch) || ~isscalar(sourceEpoch) || ~isfinite(sourceEpoch) || ...
                    ~isstruct(trace) || ~isscalar(trace) || ...
                    ~all(isfield(trace,{'Times','Positions','Velocities','EndTime','Segments','Event'})) || ...
                    isempty(trace.Times) || ~isstruct(metadata) || ~isscalar(metadata)
                error('msp:InvalidEncounter','交会分析需要完整的稠密轨迹与有效起始时刻。');
            end
            if trace.EndTime>trace.Times(1) && isempty(trace.Segments)
                error('msp:InvalidEncounter','交会分析需要 DenseOutput 轨迹。');
            end
            targetId=string(targetId); [target,index]=msp.EncounterPredictor.target(world,targetId);
            trace=msp.EncounterPredictor.displayTrace(trace);
            nodeEpoch=NaN; applied=false; duration=trace.EndTime-sourceEpoch;
            if isfield(metadata,'NodeEpoch'), nodeEpoch=metadata.NodeEpoch; end
            if isfield(metadata,'PlanApplied'), applied=metadata.PlanApplied; end
            if isfield(metadata,'RequestedDuration'), duration=metadata.RequestedDuration; end
            [centers,~]=msp.EncounterPredictor.targetStates(world,index,trace.Times);
            [entries,exits,candidates,startsInside]=msp.EncounterPredictor.events(world,target,index,trace);
            firstEntry=msp.EncounterPredictor.emptyEvent(); firstExit=firstEntry;
            hasEncounter=startsInside || ~isempty(entries);
            lower=trace.Times(1); upper=trace.EndTime;
            if ~startsInside && ~isempty(entries), firstEntry=entries(1); lower=firstEntry.Time; end
            if startsInside
                firstEntry=msp.EncounterPredictor.eventAt(world,target,index,lower, ...
                    [trace.Positions(:,1);trace.Velocities(:,1)],false);
            end
            if hasEncounter && ~isempty(exits)
                eligible=find([exits.Time]>lower+1e-6,1);
                if ~isempty(eligible), firstExit=exits(eligible); upper=firstExit.Time; end
            end
            eligible=find([candidates.Time]>=lower-1e-6 & [candidates.Time]<=upper+1e-6);
            if isempty(eligible), eligible=1:numel(candidates); end
            periapsis=eligible([candidates(eligible).IsPeriapsis]);
            if hasEncounter && ~isempty(periapsis)
                closest=candidates(periapsis(1));
            else
                [~,best]=min([candidates(eligible).Distance]); closest=candidates(eligible(best));
            end
            region=msp.ReferenceFrame.regions(world,closest.Time);
            soi=region(string({region.Id})==targetId).Radius;
            capture=msp.EncounterPredictor.capture(target,closest,hasEncounter,soi);
            [status,statusText]=msp.EncounterPredictor.classify(target,trace,hasEncounter,closest);
            result=struct('TargetId',targetId,'TargetName',string(target.Name), ...
                'SourceEpoch',sourceEpoch,'NodeEpoch',nodeEpoch,'PlanApplied',applied, ...
                'RequestedDuration',duration,'EndTime',trace.EndTime, ...
                'Trace',trace,'Times',trace.Times,'Positions',trace.Positions,'Velocities',trace.Velocities, ...
                'TargetPositions',centers,'Entry',firstEntry,'Exit',firstExit,'Closest',closest, ...
                'Entries',entries,'Exits',exits,'HasEncounter',hasEncounter, ...
                'StartsInsideSOI',startsInside,'SOIRadius',soi, ...
                'PeriapsisResolved',closest.IsPeriapsis,'Capture',capture, ...
                'Status',status,'StatusText',statusText,'TerminalEvent',trace.Event, ...
                'PredictionComplete',trace.Event.Kind~="none" || closest.IsPeriapsis);
        end
    end

    methods (Static,Access=private)
        function trace=displayTrace(trace)
            if ~isfield(trace,'DisplayEndTime') || ~isfinite(trace.DisplayEndTime) || ...
                    trace.DisplayEndTime>=trace.EndTime, return; end
            finish=max(trace.Times(1),trace.DisplayEndTime);
            segments=trace.Segments;
            keep=[segments.Time]<finish;
            segments=segments(keep);
            if isempty(segments)
                state=[trace.Positions(:,1);trace.Velocities(:,1)];
            else
                segment=segments(end);
                segment.Fraction=min(segment.Fraction,(finish-segment.Time)/segment.Step);
                state=msp.EncounterPredictor.interpolate(segment.Coefficients,segment.Fraction);
                segments(end)=segment;
            end
            keep=trace.Times<finish;
            trace.Times=[trace.Times(keep) finish];
            trace.Positions=[trace.Positions(:,keep) state(1:3)];
            trace.Velocities=[trace.Velocities(:,keep) state(4:6)];
            trace.Segments=segments; trace.EndTime=finish;
            trace.EndPosition=state(1:3); trace.EndVelocity=state(4:6);
            if trace.Event.Kind~="none" && trace.Event.Time>finish
                trace.Event=struct('BodyId',"",'BodyName',"",'Kind',"none",'Time',NaN, ...
                    'Position',zeros(3,1),'Velocity',zeros(3,1));
                trace.Truncated=false;
            end
        end

        function [body,index]=target(world,id)
            if ~isscalar(id) || strlength(id)==0
                error('msp:InvalidEncounter','请选择一个有效的目标天体。');
            end
            if isfield(world,'System')
                index=find(string({world.System.Bodies.Id})==id,1);
                if isempty(index), error('msp:InvalidEncounter','目标天体不在当前世界中。'); end
                body=world.System.Bodies(index);
            else
                if id~=msp.ReferenceFrame.homeId(world)
                    error('msp:InvalidEncounter','目标天体不在当前世界中。');
                end
                index=1; body=struct('Id',id,'Name',world.Name,'Radius',world.Radius, ...
                    'Mu',world.Mu,'Atmosphere',struct('Height',world.AtmosphereHeight));
            end
        end

        function joined=join(before,after)
            joined=after;
            % The node sample carries the post-impulse velocity. Dense
            % pre-node and post-node segments keep their separate limits.
            joined.Times=[before.Times(1:end-1) after.Times];
            joined.Positions=[before.Positions(:,1:end-1) after.Positions];
            joined.Velocities=[before.Velocities(:,1:end-1) after.Velocities];
            joined.Segments=[before.Segments after.Segments];
            joined.AcceptedSteps=before.AcceptedSteps+after.AcceptedSteps;
            joined.RejectedSteps=before.RejectedSteps+after.RejectedSteps;
        end

        function [positions,velocities]=targetStates(world,index,times)
            positions=zeros(3,numel(times)); velocities=positions;
            if ~isfield(world,'System'), return; end
            home=find(string({world.System.Bodies.Id})==msp.ReferenceFrame.homeId(world),1);
            if msp.GravityModel.isNBody(world)
                [allPositions,allVelocities]=msp.NBodyEphemeris.sampleTimes(world.System,times);
                positions=reshape(allPositions(:,index,:)-allPositions(:,home,:),3,[]);
                velocities=reshape(allVelocities(:,index,:)-allVelocities(:,home,:),3,[]);
            else
                for k=1:numel(times)
                    states=msp.CelestialEphemeris.stateAt(world.System,times(k));
                    positions(:,k)=states(index).Position-states(home).Position;
                    velocities(:,k)=states(index).Velocity-states(home).Velocity;
                end
            end
        end

        function [entries,exits,candidates,inside]=events(world,target,index,trace)
            empty=msp.EncounterPredictor.emptyEvent(); entries=repmat(empty,1,0); exits=entries;
            first=msp.EncounterPredictor.eventAt(world,target,index,trace.Times(1), ...
                [trace.Positions(:,1);trace.Velocities(:,1)],false);
            candidates=first;
            region=msp.ReferenceFrame.regions(world,first.Time);
            initialRadius=region(string({region.Id})==string(target.Id)).Radius;
            inside=first.Distance<=initialRadius;
            segments=trace.Segments;
            if isempty(segments), return; end
            sampleTimes=unique([[segments.Time] [segments.Time]+[segments.Step]]);
            [positions,velocities]=msp.EncounterPredictor.targetStates(world,index,sampleTimes);
            for k=1:numel(segments)
                segment=segments(k); h=segment.Step; limit=segment.Fraction;
                left=find(sampleTimes==segment.Time,1); right=find(sampleTimes==segment.Time+h,1);
                p0=positions(:,left); p1=positions(:,right);
                v0=velocities(:,left); v1=velocities(:,right);
                delta=p1-p0;
                body=zeros(3,size(segment.Coefficients,2));
                body(:,1:4)=[p0,h*v0,3*delta-h*(2*v0+v1),-2*delta+h*(v0+v1)];
                relative=segment.Coefficients(1:3,:)-body;
                scale=max(target.Radius,norm(relative(:,1))); relative=relative/scale;
                degree=2*(size(relative,2)-1); squared=zeros(1,degree+1);
                for axis=1:3, squared=squared+conv(relative(axis,:),relative(axis,:)); end
                derivative=(1:degree).*squared(2:end);
                stationary=msp.EncounterPredictor.realRoots(derivative,limit);
                for theta=stationary
                    if segment.Time+h*theta<=trace.Times(1)+1e-6 || ...
                            segment.Time+h*theta>=trace.EndTime-1e-6, continue; end
                    gap=1e-5;
                    before=polyval(fliplr(derivative),theta-gap);
                    after=polyval(fliplr(derivative),theta+gap);
                    if before>=0 || after<=0, continue; end
                    % Refine a genuine local minimum against the queried
                    % target ephemeris rather than the endpoint cubic alone.
                    span=min(.25,max(.01,min(theta,limit-theta)/2));
                    lo=max(0,theta-span); hi=min(limit,theta+span);
                    if theta<=1e-9 || abs(theta-limit)<=1e-9
                        % The boundary itself is exact. Optimizing a closed
                        % interval would move it just to the left/right and
                        % choose the wrong velocity limit at an impulse.
                        minimum=0; if theta>1e-9, minimum=limit; end
                    else
                        minimum=fminbnd(@(x)msp.EncounterPredictor.distanceSquared(world,index,segment,x), ...
                            lo,hi,optimset('TolX',1e-10,'Display','off'));
                    end
                    state=msp.EncounterPredictor.interpolate(segment.Coefficients,minimum);
                    time=segment.Time+h*minimum;
                    [state,impulse]=msp.EncounterPredictor.rightLimit(segments,k,time,state);
                    event=msp.EncounterPredictor.eventAt(world,target,index,time,state,true);
                    if impulse>0 && ~msp.EncounterPredictor.minimumAcrossImpulse(world,index,segments,impulse,event)
                        continue;
                    end
                    candidates(end+1)=event; %#ok<AGROW>
                end
                terminal=msp.EncounterPredictor.interpolate(segment.Coefficients,limit);
                terminal=msp.EncounterPredictor.rightLimit(segments,k,segment.Time+h*limit,terminal);
                candidates(end+1)=msp.EncounterPredictor.eventAt(world,target,index, ...
                    segment.Time+h*limit,terminal,false); %#ok<AGROW>
                region0=msp.ReferenceFrame.regions(world,segment.Time);
                radius0=region0(string({region0.Id})==string(target.Id)).Radius;
                if ~isfinite(radius0), continue; end
                region1=msp.ReferenceFrame.regions(world,segment.Time+h);
                radius1=region1(string({region1.Id})==string(target.Id)).Radius;
                polynomial=squared;
                radial=conv([radius0 radius1-radius0]/scale,[radius0 radius1-radius0]/scale);
                polynomial(1:3)=polynomial(1:3)-radial;
                intersections=msp.EncounterPredictor.realRoots(polynomial,limit);
                for theta=intersections
                    margin=1e-5;
                    before=polyval(fliplr(polynomial),theta-margin);
                    after=polyval(fliplr(polynomial),theta+margin);
                    if before*after>=0, continue; end
                    state=msp.EncounterPredictor.interpolate(segment.Coefficients,theta);
                    state=msp.EncounterPredictor.rightLimit(segments,k,segment.Time+h*theta,state);
                    event=msp.EncounterPredictor.eventAt(world,target,index,segment.Time+h*theta,state,false);
                    if event.Time<=trace.Times(1)+1e-6, continue; end
                    if before>0
                        if isempty(entries) || abs(entries(end).Time-event.Time)>1e-5
                            entries(end+1)=event; %#ok<AGROW>
                        end
                    elseif isempty(exits) || abs(exits(end).Time-event.Time)>1e-5
                        exits(end+1)=event; %#ok<AGROW>
                    end
                end
            end
            [~,order]=sort([candidates.Time]); candidates=candidates(order);
        end

        function value=distanceSquared(world,index,segment,theta)
            craft=msp.EncounterPredictor.interpolate(segment.Coefficients,theta);
            target=msp.EncounterPredictor.targetStates(world,index,segment.Time+segment.Step*theta);
            relative=craft(1:3)-target; value=dot(relative,relative);
        end

        function [state,impulse]=rightLimit(segments,index,time,state)
            impulse=0; tolerance=32*eps(max(1,abs(time)));
            right=index;
            if time>segments(index).Time+tolerance, right=index+1; end
            if right>numel(segments) || abs(segments(right).Time-time)>tolerance, return; end
            state=segments(right).Coefficients(:,1);
            if right<=1, return; end
            previous=segments(right-1);
            if abs(previous.Time+previous.Step*previous.Fraction-time)>tolerance, return; end
            left=msp.EncounterPredictor.interpolate(previous.Coefficients,previous.Fraction);
            if norm(left(4:6)-state(4:6))>1e-8*max(1,norm(state(4:6)))
                impulse=right;
            end
        end

        function yes=minimumAcrossImpulse(world,target,segments,right,event)
            before=segments(right-1); after=segments(right);
            delta=min([.1,.01*before.Step*before.Fraction,.01*after.Step*after.Fraction]);
            a=(event.Time-delta-before.Time)/before.Step;
            b=delta/after.Step;
            left=msp.EncounterPredictor.distanceSquared(world,target,before,a);
            following=msp.EncounterPredictor.distanceSquared(world,target,after,b);
            square=event.Distance^2; tolerance=1e-10*max(1,square);
            yes=left>=square-tolerance && following>=square-tolerance;
        end

        function rootsHere=realRoots(polynomial,limit)
            highest=find(abs(polynomial)>1e-14*max(1,max(abs(polynomial))),1,'last');
            rootsHere=[];
            if isempty(highest) || highest<2, return; end
            candidates=roots(fliplr(polynomial(1:highest)));
            candidates=real(candidates(abs(imag(candidates))<1e-7));
            rootsHere=sort(max(0,min(limit,candidates(candidates>=-1e-10 & candidates<=limit+1e-10))))';
        end

        function event=eventAt(world,target,index,time,state,isPeriapsis)
            [position,velocity]=msp.EncounterPredictor.targetStates(world,index,time);
            r=state(1:3)-position; v=state(4:6)-velocity; distance=norm(r);
            event=struct('Time',time,'Position',state(1:3),'Velocity',state(4:6), ...
                'TargetPosition',position,'TargetVelocity',velocity, ...
                'RelativePosition',r,'RelativeVelocity',v,'Distance',distance, ...
                'Altitude',distance-target.Radius,'Speed',norm(v), ...
                'Energy',dot(v,v)/2-target.Mu/distance, ...
                'IsPeriapsis',logical(isPeriapsis),'Valid',true);
        end

        function event=emptyEvent()
            event=struct('Time',NaN,'Position',nan(3,1),'Velocity',nan(3,1), ...
                'TargetPosition',nan(3,1),'TargetVelocity',nan(3,1), ...
                'RelativePosition',nan(3,1),'RelativeVelocity',nan(3,1), ...
                'Distance',NaN,'Altitude',NaN,'Speed',NaN,'Energy',NaN, ...
                'IsPeriapsis',false,'Valid',false);
        end

        function capture=capture(target,closest,encounter,soi)
            capture=struct('Available',false,'Usable',false,'Reason',"", ...
                'ThresholdDeltaV',NaN,'MinimumDeltaV',NaN,'BoundDeltaV',NaN, ...
                'CircularDeltaV',NaN,'DeltaVelocity',nan(3,1),'BoundDeltaVelocity',nan(3,1), ...
                'BoundApoapsisAltitude',NaN,'Epoch',closest.Time,'CircularAltitude',closest.Altitude);
            if ~encounter, capture.Reason="轨迹尚未进入目标影响范围。"; return; end
            if ~closest.IsPeriapsis, capture.Reason="预测时段内尚未解析出未来近拱点。"; return; end
            if closest.Distance>soi
                capture.Reason="近拱点位于目标影响范围之外。"; return;
            end
            safe=target.Atmosphere.Height+max(100,.01*target.Radius);
            if closest.Altitude<=safe
                capture.Reason="近拱点过低，请先避开地表或大气。"; return;
            end
            r=closest.RelativePosition; v=closest.RelativeVelocity; radius=norm(r);
            transverse=v-dot(v,r)*r/radius^2;
            if norm(transverse)<=1e-8
                capture.Reason="径向掠入无法形成安全环绕轨道。"; return;
            end
            direction=transverse/norm(transverse); circular=sqrt(target.Mu/radius);
            escape=sqrt(2)*circular;
            apo=max(radius,.8*soi);
            if ~isfinite(apo), apo=2*radius; end
            bound=sqrt(target.Mu*(2/radius-2/(radius+apo)));
            capture.ThresholdDeltaV=max(0,norm(v)-escape);
            capture.MinimumDeltaV=capture.ThresholdDeltaV;
            capture.DeltaVelocity=circular*direction-v;
            capture.BoundDeltaVelocity=bound*direction-v;
            capture.CircularDeltaV=norm(capture.DeltaVelocity);
            capture.BoundDeltaV=norm(capture.BoundDeltaVelocity);
            capture.BoundApoapsisAltitude=apo-target.Radius;
            capture.Available=true; capture.Usable=true;
        end

        function [status,text]=classify(target,trace,encounter,closest)
            if trace.Event.Kind~="none" && trace.Event.BodyId==string(target.Id)
                if trace.Event.Kind=="surface", status="impact"; text="预计撞击目标地表";
                else, status="atmosphere"; text="预计进入目标大气"; end
            elseif trace.Event.Kind~="none"
                status="blocked"; text="途中将进入 "+trace.Event.BodyName+" 的大气或地表";
            elseif encounter && closest.Energy<0
                status="bound"; text="目标相对轨道能量为负";
            elseif encounter && closest.IsPeriapsis
                status="flyby"; text="预计飞越目标";
            elseif closest.Time>=trace.EndTime-1e-4
                status="approach"; text="预测终点仍在接近目标";
            elseif encounter
                status="departing"; text="正在飞离目标，未找到未来近拱点";
            else
                status="miss"; text="本次预测未进入目标影响范围";
            end
        end

        function state=interpolate(coefficients,theta)
            state=coefficients(:,end);
            for column=size(coefficients,2)-1:-1:1
                state=state*theta+coefficients(:,column);
            end
        end
    end
end
