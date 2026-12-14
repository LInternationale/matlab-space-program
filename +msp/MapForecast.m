classdef MapForecast
    %MAPFORECAST Pure map numerics, suitable for an App Designer background task.
    % Flight integration remains authoritative. A result bundles every path
    % and clickable time range from one immutable state/queue snapshot.
    methods (Static)
        function result=compute(snapshot,nodes,token)
            if nargin<2, nodes={}; end
            if nargin<3, token=0; end
            if isstruct(nodes), nodes=num2cell(nodes); end
            s=snapshot.State;
            source=struct('Time',s.t,'Position',s.r(:),'Velocity',s.v(:), ...
                'Phase',string(s.phase),'Stage',s.stage);
            if string(s.phase)=="flight"
                prediction=msp.MapForecast.predictCurve(snapshot,s.t,s.r,s.v);
            else
                prediction=struct('Times',s.t,'Positions',s.r(:),'Velocities',s.v(:));
            end
            route=[]; planned=[]; plannedSource=[]; coast=zeros(3,0);
            actualTrace=prediction; plannedTrace=[];
            if ~isempty(nodes) && string(s.phase)=="flight"
                route=msp.ManeuverRoute.build(snapshot,nodes,prediction);
                coast=route.CoastPath; positions=zeros(3,0);
                for segment=route.Segments
                    positions=[positions segment.Trace.Positions nan(3,1)]; %#ok<AGROW>
                end
                planned=struct('Positions',positions);
                plannedSource=struct('Nodes',{nodes},'Time',s.t,'Position',s.r(:), ...
                    'Velocity',s.v(:),'Stage',s.stage);
                actualTrace=route.ActualTrace; plannedTrace=route.Segments;
            end
            result=struct('Token',token,'World',snapshot.World,'Source',source, ...
                'NodeKey',{msp.MapForecast.nodeKey(nodes)},'Snapshot',snapshot, ...
                'Prediction',prediction,'Route',route,'PlannedPrediction',planned, ...
                'PlannedSource',plannedSource,'PlannedCoast',coast, ...
                'ActualTrace',actualTrace,'PlannedTrace',plannedTrace, ...
                'ActualEncounters',msp.LiveEncounterPreview.computeEncounters(snapshot.World,actualTrace,"actual"), ...
                'PlannedEncounters',msp.LiveEncounterPreview.computeEncounters(snapshot.World,plannedTrace,"maneuver"));
        end

        function key=nodeKey(nodes)
            if isstruct(nodes), nodes=num2cell(nodes); end
            key=cell(1,numel(nodes));
            for k=1:numel(nodes)
                node=nodes{k}; item=struct();
                % Positions, samples and remaining burn duration are derived
                % presentation. Queue identity is its epoch and SI impulse.
                names={'Epoch','SourceEpoch','SourceStage','DeltaVelocity'};
                for j=1:numel(names)
                    if isfield(node,names{j}), item.(names{j})=node.(names{j}); end
                end
                if isfield(node,'UseLocalComponents') && isequal(node.UseLocalComponents,true)
                    item.UseLocalComponents=true; item.Components=node.Components;
                end
                key{k}=item;
            end
        end

        function same=sameNodeIdentity(before,after)
            same=numel(before)==numel(after);
            if ~same, return; end
            for k=1:numel(before)
                a=before{k}; b=after{k};
                if isfield(a,'DeltaVelocity'), a=rmfield(a,'DeltaVelocity'); end
                if isfield(b,'DeltaVelocity'), b=rmfield(b,'DeltaVelocity'); end
                if ~isequaln(a,b), same=false; return; end
            end
        end

        function trace=predictCurve(snapshot,epoch,position,velocity)
            world=snapshot.World;
            if msp.GravityModel.isNBody(world)
                reference=msp.ReferenceFrame.describe(world,epoch,position,velocity,"");
                duration=min(21600,1.12*msp.TrajectoryPredictor.horizon( ...
                    reference.World,reference.Position,reference.Velocity));
                options=struct('Samples',2,'MaxStep',60,'RelTol',1e-8, ...
                    'Boundary','atmosphere','DenseOutput',true);
                raw=msp.TrajectoryPredictor.propagate(world,epoch,position,velocity,duration,options);
                trace=msp.OrbitCurve.fromTrace(world,raw,reference.Id);
            else
                % Minimal scene fixtures may deliberately omit ephemerides.
                duration=min(21600,1.12*msp.TrajectoryPredictor.horizon(world,position,velocity));
                duration=min(duration,msp.ManeuverPlanner.boundaryTime( ...
                    position,velocity,world.Mu,world.Radius+max(0,world.AtmosphereHeight)));
                evaluator=@(time)msp.MapForecast.keplerState(position,velocity,world.Mu,time-epoch);
                trace=msp.OrbitCurve.sample(evaluator,epoch+linspace(0,duration,33),struct('Mu',world.Mu));
                trace.Segments=struct([]);
                trace.EndTime=trace.Times(end); trace.EndPosition=trace.Positions(:,end);
                trace.EndVelocity=trace.Velocities(:,end);
            end
        end
    end
    methods (Static,Access=private)
        function state=keplerState(position,velocity,mu,elapsed)
            [position,velocity]=msp.ManeuverPlanner.propagate(position,velocity,mu,elapsed);
            state=[position(:);velocity(:)];
        end
    end
end
