classdef FlightCheckpoint
    %FLIGHTCHECKPOINT Plain-data flight, node credit and mission persistence.
    methods (Static)
        function data=capture(model,queue,missions,ui)
            if nargin<4, ui=struct(); end
            data=struct('Version',1,'Flight',model.exportState(),'Maneuvers',queue.exportState(), ...
                'Missions',missions.exportState(),'UI',ui);
        end
        function [model,queue,missions,ui]=restore(data)
            if ~isstruct(data) || ~isscalar(data) || ~all(isfield(data,{'Version','Flight','Maneuvers','Missions','UI'})) || ...
                    ~isequal(data.Version,1) || ~isstruct(data.UI) || ~isscalar(data.UI) || ...
                    ~msp.FlightCheckpoint.plainData(data.UI) || ...
                    ~isstruct(data.Missions) || ~isscalar(data.Missions) || ~isfield(data.Missions,'Pack')
                error('msp:Checkpoint','不是完整的 MSP 飞行存档。');
            end
            % Validate a complete candidate before the session swaps handles.
            try
                model=msp.Simulation(); model.importState(data.Flight);
                queue=msp.ManeuverQueue(); queue.importState(data.Maneuvers);
                for k=1:numel(data.Maneuvers.Sources)
                    source=data.Maneuvers.Sources{k};
                    if ~isequaln(source.World,model.World) || ~isequaln(source.Craft,model.Craft)
                        error('msp:Checkpoint','机动队列属于不同的世界或航天器。');
                    end
                end
                if ~isempty(queue.ExecutionPlan) && queue.ExecutionPlan.SourceEpoch>model.State.t+1e-8
                    error('msp:Checkpoint','活动机动的初态晚于当前飞行。');
                end
                missions=msp.MissionTracker(data.Missions.Pack);
                missions.importState(data.Missions,model.snapshot());
            catch exception
                error('msp:Checkpoint','无法恢复飞行存档：%s',exception.message);
            end
            ui=data.UI;
        end
    end
    methods (Static,Access=private)
        function yes=plainData(value)
            yes=isnumeric(value) || islogical(value) || ischar(value) || isstring(value);
            if isstruct(value)
                yes=true; names=fieldnames(value);
                for k=1:numel(value)
                    for j=1:numel(names)
                        if ~msp.FlightCheckpoint.plainData(value(k).(names{j})), yes=false; return; end
                    end
                end
            elseif iscell(value)
                yes=true;
                for k=1:numel(value)
                    if ~msp.FlightCheckpoint.plainData(value{k}), yes=false; return; end
                end
            end
        end
    end
end
