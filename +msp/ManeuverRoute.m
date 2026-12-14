classdef ManeuverRoute
    %MANEUVERROUTE Sequential hypothetical impulses on one physical route.
    % Integrated endpoints retain node-to-node continuity even when display
    % geometry is limited to the first revolution of a recurring orbit.
    methods (Static)
        function route=build(snapshot,nodes,actualRaw,options)
            if nargin<2 || isempty(nodes), nodes={}; end
            if nargin<3, actualRaw=[]; end
            if nargin<4, options=struct(); end
            if isstruct(nodes), nodes=num2cell(nodes); end
            if ~iscell(nodes), error('msp:InvalidRoute','机动队列必须由节点结构组成。'); end
            s=snapshot.State; world=snapshot.World;
            epochs=zeros(1,numel(nodes));
            for k=1:numel(nodes)
                node=nodes{k};
                if ~isstruct(node) || ~isscalar(node) || ~all(isfield(node,{'Epoch','DeltaVelocity'}))
                    error('msp:InvalidRoute','机动节点缺少时刻或三维 Δv。');
                end
                epoch=node.Epoch;
                if isfield(node,'EffectiveEpoch'), epoch=node.EffectiveEpoch; end
                if ~isnumeric(epoch) || ~isreal(epoch) || ~isscalar(epoch) || ~isfinite(epoch) || ...
                        epoch<s.t || ~isnumeric(node.DeltaVelocity) || ~isreal(node.DeltaVelocity) || ...
                        numel(node.DeltaVelocity)~=3 || any(~isfinite(node.DeltaVelocity(:)))
                    error('msp:InvalidRoute','机动节点必须使用当前或未来时刻及有限三维 Δv。');
                end
                epochs(k)=epoch;
            end
            if any(diff(epochs)<=0), error('msp:InvalidRoute','机动节点须按时刻严格递增。'); end
            if string(s.phase)~="flight", error('msp:InvalidRoute','机动路线需要飞行状态。'); end
            settings=struct('Horizon',[],'MaxStep',60,'RelTol',1e-8,'MaxSamples',2001);
            fields=fieldnames(options);
            for k=1:numel(fields)
                if ~isfield(settings,fields{k}), error('msp:InvalidRoute','未知机动路线选项。'); end
                settings.(fields{k})=options.(fields{k});
            end
            numerical=struct('Samples',2,'DenseOutput',true,'Boundary',"atmosphere", ...
                'MaxStep',settings.MaxStep,'RelTol',settings.RelTol);
            if ~msp.ManeuverRoute.reusable(actualRaw,s)
                duration=msp.ManeuverRoute.horizon(world,s.t,s.r,s.v,settings.Horizon);
                actualRaw=msp.TrajectoryPredictor.propagate(world,s.t,s.r,s.v,duration,numerical);
            end
            actual=msp.ManeuverRoute.displayCurve(world,actualRaw,settings.MaxSamples);
            firstEpoch=Inf; if ~isempty(epochs), firstEpoch=epochs(1); end
            actual.RouteIndex=0; actual.Channel="actual";
            actual.PickMinEpoch=s.t; actual.PickMaxEpoch=min(firstEpoch,actual.DisplayEndTime);
            segmentTemplate=struct('RouteIndex',0,'NodeIndex',0,'NodeId',"", ...
                'StartEpoch',NaN,'EndEpoch',NaN,'NextNodeEpoch',Inf,'OriginalEpoch',NaN, ...
                'SourcePosition',zeros(3,1),'SourceVelocity',zeros(3,1),'Trace',[]);
            nodeTemplate=struct('RouteIndex',0,'NodeIndex',0,'NodeId',"",'Epoch',NaN, ...
                'OriginalEpoch',NaN,'Position',zeros(3,1),'PreVelocity',zeros(3,1), ...
                'PostVelocity',zeros(3,1),'DeltaVelocity',zeros(3,1));
            route=struct('SourceEpoch',s.t,'ActualTrace',actual,'CombinedTrace',msp.ManeuverRoute.physicalTrace(actualRaw), ...
                'CoastTrace',[],'PreNodeTrace',[], ...
                'CoastPath',zeros(3,0),'CoastTimes',zeros(1,0), ...
                'CoastMaxEpoch',actual.PickMaxEpoch,'Segments',repmat(segmentTemplate,1,0), ...
                'Nodes',repmat(nodeTemplate,1,0),'Blocked',false,'Reason',"",'CompletedNodes',0);
            if isempty(nodes), return; end
            if firstEpoch<=actualRaw.EndTime
                coast=msp.ManeuverRoute.clipEnd(actualRaw,firstEpoch);
            elseif actualRaw.Event.Kind~="none"
                coast=actualRaw;
            else
                coast=msp.TrajectoryPredictor.propagate(world,s.t,s.r,s.v,firstEpoch-s.t,numerical);
            end
            route.CoastTrace=msp.ManeuverRoute.displayCurve(world,coast,settings.MaxSamples);
            route.CombinedTrace=msp.ManeuverRoute.physicalTrace(coast);
            route.PreNodeTrace=route.CoastTrace;
            route.CoastPath=route.CoastTrace.Positions; route.CoastTimes=route.CoastTrace.Times;
            if coast.Event.Kind~="none"
                route.Blocked=true; route.Reason="到达首个节点前将进入 "+coast.Event.BodyName+" 的大气或地表。";
                return;
            end
            position=coast.EndPosition; velocity=coast.EndVelocity;
            for k=1:numel(nodes)
                node=nodes{k}; epoch=epochs(k); routeIndex=k; nodeId=string(k);
                if isfield(node,'QueueIndex'), routeIndex=node.QueueIndex; end
                if isfield(node,'Id'), nodeId=string(node.Id); end
                originalEpoch=node.Epoch;
                if isfield(node,'OriginalEpoch'), originalEpoch=node.OriginalEpoch; end
                delta=node.DeltaVelocity(:);
                if isfield(node,'UseLocalComponents') && isequal(node.UseLocalComponents,true)
                    if ~isfield(node,'Components') || ~isnumeric(node.Components) || ...
                            ~isreal(node.Components) || numel(node.Components)~=3 || ...
                            any(~isfinite(node.Components(:)))
                        error('msp:InvalidRoute','草稿机动分量必须为有限三维向量。');
                    end
                    reference=msp.ReferenceFrame.describe(world,epoch,position,velocity,"");
                    [basis,valid]=msp.NavigationFrame.basis(reference.Position,reference.Velocity);
                    if ~all(valid), error('msp:InvalidRoute','草稿节点无法定义完整机动方向。'); end
                    delta=basis*node.Components(:);
                end
                post=velocity+delta;
                route.Nodes(end+1)=struct('RouteIndex',routeIndex,'NodeIndex',routeIndex,'NodeId',nodeId, ...
                    'Epoch',epoch,'OriginalEpoch',originalEpoch,'Position',position,'PreVelocity',velocity, ...
                    'PostVelocity',post,'DeltaVelocity',delta);
                nextEpoch=Inf;
                if k<numel(nodes), nextEpoch=epochs(k+1); duration=nextEpoch-epoch;
                else, duration=msp.ManeuverRoute.horizon(world,epoch,position,post,settings.Horizon); end
                raw=msp.TrajectoryPredictor.propagate(world,epoch,position,post,duration,numerical);
                route.CombinedTrace=msp.ManeuverRoute.join(route.CombinedTrace,raw);
                trace=msp.ManeuverRoute.displayCurve(world,raw,settings.MaxSamples);
                trace.RouteIndex=routeIndex; trace.Channel="maneuver";
                trace.PickMinEpoch=epoch; trace.PickMaxEpoch=min(nextEpoch,trace.DisplayEndTime);
                trace.NodeEpoch=epoch; trace.NextNodeEpoch=nextEpoch;
                route.Segments(end+1)=struct('RouteIndex',routeIndex,'NodeIndex',routeIndex,'NodeId',nodeId, ...
                    'StartEpoch',epoch,'EndEpoch',raw.EndTime,'NextNodeEpoch',nextEpoch, ...
                    'OriginalEpoch',originalEpoch,'SourcePosition',position,'SourceVelocity',post,'Trace',trace);
                route.CompletedNodes=k;
                if raw.Event.Kind~="none"
                    route.Blocked=true; route.Reason="后续路线将进入 "+raw.Event.BodyName+" 的大气或地表。";
                    break;
                end
                position=raw.EndPosition; velocity=raw.EndVelocity;
            end
        end
    end
    methods (Static,Access=private)
        function yes=reusable(trace,state)
            fields={'Times','Positions','Velocities','Segments','Event','EndTime','EndPosition','EndVelocity'};
            yes=isstruct(trace) && isscalar(trace) && all(isfield(trace,fields)) && ~isempty(trace.Times);
            if ~yes, return; end
            yes=trace.Times(1)==state.t && norm(trace.Positions(:,1)-state.r(:))<1e-8 && ...
                norm(trace.Velocities(:,1)-state.v(:))<1e-10 && ...
                (trace.EndTime==state.t || ~isempty(trace.Segments));
        end

        function duration=horizon(world,time,position,velocity,requested)
            if ~isempty(requested)
                if ~isnumeric(requested) || ~isreal(requested) || ~isscalar(requested) || ...
                        ~isfinite(requested) || requested<=0 || requested>7*86400
                    error('msp:InvalidRoute','路线预测时长须在 0 至 7 天内。');
                end
                duration=requested; return;
            end
            reference=msp.ReferenceFrame.describe(world,time,position,velocity,"");
            duration=min(21600,1.12*msp.TrajectoryPredictor.horizon(reference.World, ...
                reference.Position,reference.Velocity));
        end

        function trace=displayCurve(world,raw,maximum)
            if isfield(raw,'DisplayEndTime') && isfield(raw,'IsPeriodic') && ...
                    raw.DisplayEndTime<=raw.EndTime && raw.Times(end)==raw.DisplayEndTime && ...
                    numel(raw.Times)<=maximum
                trace=raw; return; % The scene already sampled this coast.
            end
            reference=msp.ReferenceFrame.describe(world,raw.Times(1),raw.Positions(:,1),raw.Velocities(:,1),"");
            trace=msp.OrbitCurve.fromTrace(world,raw,reference.Id,struct('MaxSamples',maximum));
        end

        function trace=clipEnd(trace,finish)
            if finish>=trace.EndTime, return; end
            state=msp.OrbitCurve.sampleTrace(trace,finish);
            segments=trace.Segments; segments=segments([segments.Time]<finish);
            if ~isempty(segments)
                segments(end).Fraction=min(segments(end).Fraction, ...
                    (finish-segments(end).Time)/segments(end).Step);
            end
            selected=trace.Times<finish;
            trace.Times=[trace.Times(selected) finish];
            trace.Positions=[trace.Positions(:,selected) state(1:3)];
            trace.Velocities=[trace.Velocities(:,selected) state(4:6)];
            trace.Segments=segments; trace.EndTime=finish;
            trace.EndPosition=state(1:3); trace.EndVelocity=state(4:6);
            trace.Event=struct('BodyId',"",'BodyName',"",'Kind',"none",'Time',NaN, ...
                'Position',zeros(3,1),'Velocity',zeros(3,1)); trace.Truncated=false;
        end

        function trace=physicalTrace(trace)
            % Display metadata must never truncate the physical chain used
            % to predict a later capture or a downstream node.
            displayFields={'DisplayEndTime','IsPeriodic','Period','SamplingLimited'};
            present=displayFields(isfield(trace,displayFields));
            if ~isempty(present), trace=rmfield(trace,present); end
            keep=trace.Times<trace.EndTime;
            trace.Times=[trace.Times(keep) trace.EndTime];
            trace.Positions=[trace.Positions(:,keep) trace.EndPosition];
            trace.Velocities=[trace.Velocities(:,keep) trace.EndVelocity];
        end

        function combined=join(before,after)
            before=msp.ManeuverRoute.physicalTrace(before);
            after=msp.ManeuverRoute.physicalTrace(after); combined=after;
            combined.Times=[before.Times(1:end-1) after.Times];
            combined.Positions=[before.Positions(:,1:end-1) after.Positions];
            combined.Velocities=[before.Velocities(:,1:end-1) after.Velocities];
            combined.Segments=[before.Segments after.Segments];
            combined.AcceptedSteps=before.AcceptedSteps+after.AcceptedSteps;
            combined.RejectedSteps=before.RejectedSteps+after.RejectedSteps;
        end
    end
end
