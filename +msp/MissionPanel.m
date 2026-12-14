classdef MissionPanel < handle
    %MISSIONPANEL Optional tasks and real-flight automatic execution.
    properties (SetAccess=private)
        Tab
        Selector
        TargetSelector
        Steps
        StepDetail
        Description
        Status
        LogTitle
        ExecutionLog
        AutoButton
        TakeoverButton
        QuickSaveButton
        QuickLoadButton
        WarpButton
    end
    properties (Access=private)
        OwnsControls = true
        Pack
        BodyIds
        BodyNames
        FlybyBodyIds
        TargetAvailable = true
        LastLog = []
    end
    methods
        function obj=MissionPanel(tabs,pack,world,onAction,app)
            if nargin<5, app=[]; end
            obj.Pack=pack;
            obj.BodyIds=pack.BodyIds; obj.BodyNames=pack.BodyNames;
            regions=msp.ReferenceFrame.regions(world,0);
            obj.FlybyBodyIds=string({regions(isfinite([regions.Radius])).Id});
            if isempty(app)
                c=msp.palette();
                obj.Tab=uitab(tabs,'Title','任务','Tag','msp-missions');
                grid=uigridlayout(obj.Tab,[10 1],'RowHeight',{30,0,24,30,44,'1x',0,0,0,28}, ...
                    'ColumnWidth',{'1x'},'Padding',[6 6 6 6],'RowSpacing',3,'Scrollable','off');
                selection=uigridlayout(grid,[1 2],'ColumnWidth',{'3x','2x'}, ...
                    'RowHeight',{'1x'},'Padding',[0 0 0 0],'ColumnSpacing',6);
                selection.Layout.Row=1;
                obj.Selector=uidropdown(selection,'Items',[{'自由飞行'},cellstr(string({pack.Missions.Name}))], ...
                    'ItemsData',[{''},cellstr(string({pack.Missions.Id}))],'Tag','mission-select', ...
                    'FontSize',12,'Tooltip','飞行任务', ...
                    'ValueChangedFcn',@(~,~)onAction('mission-select'));
                obj.TargetSelector=uidropdown(selection,'Items',cellstr(obj.BodyNames),'ItemsData',cellstr(obj.BodyIds),'Tag','mission-target', ...
                    'FontSize',12,'Tooltip','任务目标天体', ...
                    'ValueChangedFcn',@(~,~)onAction('mission-target'));
                obj.Description=uilabel(grid,'Text','自由探索世界。选择任务后，进度随实际飞行自动记录。', ...
                    'WordWrap','on','VerticalAlignment','top','FontSize',11,'Visible','off');
                obj.Description.Layout.Row=2;
                obj.Status=uilabel(grid,'Text','自由飞行','FontWeight','bold','FontColor',c.primary, ...
                    'FontSize',12);
                obj.Status.Layout.Row=3;
                buttons=uigridlayout(grid,[1 2],'ColumnWidth',{'1x','1x'}, ...
                    'RowHeight',{'1x'},'Padding',[0 0 0 0],'ColumnSpacing',6);
                buttons.Layout.Row=4;
                obj.AutoButton=uibutton(buttons,'Text','全自动执行','Tag','mission-auto', ...
                    'BackgroundColor',c.primary,'FontColor',c.onPrimary,'ButtonPushedFcn',@(~,~)onAction('mission-auto'));
                obj.TakeoverButton=uibutton(buttons,'Text','手动接管','Tag','mission-takeover', ...
                    'Tooltip','按 X 或驾驶键也可随时接管。', ...
                    'ButtonPushedFcn',@(~,~)onAction('mission-takeover'));
                detailGrid=uigridlayout(grid,[1 1],'RowHeight',{'fit'},'ColumnWidth',{'1x'}, ...
                    'Padding',[0 0 0 0],'Scrollable','off');
                detailGrid.Layout.Row=5;
                obj.StepDetail=uilabel(detailGrid,'Text','选择任务以查看当前阶段', ...
                    'Tag','mission-step-detail','WordWrap','on','VerticalAlignment','top', ...
                    'FontSize',12,'FontColor',c.secondary);
                stepGrid=uigridlayout(grid,[1 1],'RowHeight',{'fit'},'ColumnWidth',{'1x'}, ...
                    'Padding',[0 0 0 0],'Scrollable','off');
                stepGrid.Layout.Row=6;
                obj.Steps=uilabel(stepGrid,'Text','尚未选择任务','Tag','mission-steps', ...
                    'WordWrap','on','VerticalAlignment','top','FontSize',12);
                obj.LogTitle=uilabel(grid,'Text','执行日志','FontSize',13,'FontWeight','bold', ...
                    'FontColor',c.primary,'Tag','mission-log-title');
                obj.LogTitle.Layout.Row=7;
                obj.ExecutionLog=uitextarea(grid,'Value',{'等待自动执行记录'},'Editable','off', ...
                    'WordWrap','on','FontSize',11,'FontName','Menlo','Tag','mission-execution-log', ...
                    'BackgroundColor',[.065 .085 .105],'FontColor',[.80 .86 .91], ...
                    'Tooltip','最新记录在上方；时间为飞行模拟时刻。');
                obj.ExecutionLog.Layout.Row=8;
                saves=uigridlayout(grid,[1 2],'ColumnWidth',{'1x','1x'}, ...
                    'RowHeight',{'1x'},'Padding',[0 0 0 0],'ColumnSpacing',6);
                saves.Layout.Row=9;
                obj.QuickSaveButton=uibutton(saves,'Text','快速保存  F5','Tag','quicksave', ...
                    'ButtonPushedFcn',@(~,~)onAction('quicksave'));
                obj.QuickLoadButton=uibutton(saves,'Text','快速恢复  F9','Tag','quickload', ...
                    'ButtonPushedFcn',@(~,~)onAction('quickload'));
                obj.WarpButton=uibutton(grid,'Text','加速至执行节点前','Tag','warp-node', ...
                    'ButtonPushedFcn',@(~,~)onAction('warp-node'));
                obj.WarpButton.Layout.Row=10;
            else
                obj.OwnsControls=false;
                obj.Tab=app.MissionOperationsTab;
                obj.Selector=app.MissionSelector;
                obj.TargetSelector=app.MissionTargetSelector;
                obj.Description=app.MissionDescription;
                obj.Status=app.MissionStatus;
                obj.AutoButton=app.MissionAutoButton;
                obj.TakeoverButton=app.MissionTakeoverButton;
                obj.StepDetail=app.MissionStepDetail;
                obj.Steps=app.MissionSteps;
                obj.LogTitle=app.MissionLogTitle;
                obj.ExecutionLog=app.MissionExecutionLog;
                obj.QuickSaveButton=app.MissionQuickSaveButton;
                obj.QuickLoadButton=app.MissionQuickLoadButton;
                obj.WarpButton=app.MissionWarpButton;
                obj.Selector.ItemsData={};
                obj.Selector.Items=[{'自由飞行'},cellstr(string({pack.Missions.Name}))];
                obj.Selector.ItemsData=[{''},cellstr(string({pack.Missions.Id}))];
                obj.Selector.Value='';
                obj.TargetSelector.ItemsData={};
                % An empty log in a restored mission must clear the previous flight.
                obj.LastLog=NaN;
            end
            obj.configureTargets("",obj.BodyIds(1));
        end

        function value=values(obj)
            obj.configureTargets(string(obj.Selector.Value),string(obj.TargetSelector.Value));
            if ~obj.TargetAvailable
                error('msp:InvalidMissionSelection','当前世界没有此任务可用的目标天体。');
            end
            value=struct('Id',string(obj.Selector.Value),'TargetId',string(obj.TargetSelector.Value));
        end

        function update(obj,vm,auto,hasQuick,canWarp)
            if ~isgraphics(obj.Tab), return; end
            if ismember(char(vm.SelectedId),obj.Selector.ItemsData), obj.Selector.Value=char(vm.SelectedId); end
            selected=obj.configureTargets(string(vm.SelectedId),string(vm.TargetId),true);
            label="自由飞行";
            switch string(vm.Status)
                case "active", label="任务进行中";
                case "completed", label="任务完成 ✓";
                case "complete", label="任务完成 ✓";
                case "failed", label="任务未完成";
            end
            if selected && obj.TargetAvailable && string(obj.TargetSelector.Value)==""
                label="请选择适用的目标天体";
            end
            if auto.Active, label=string(auto.Status); end
            if string(obj.Status.Text)~=label, obj.Status.Text=label; obj.Status.Tooltip=label; end
            rows=strings(1,numel(vm.Steps));
            for k=1:numel(vm.Steps)
                mark="· ";
                if ismember(string(vm.Steps(k).State),["completed","complete","done"]), mark="✓ ";
                elseif string(vm.Steps(k).State)=="active", mark="▶ "; end
                rows(k)=mark+string(sprintf('%02d',k))+"  "+string(vm.Steps(k).Name);
            end
            if isempty(rows), rows="尚未选择任务"; end
            stepText=strjoin(rows,newline);
            if string(obj.Steps.Text)~=stepText, obj.Steps.Text=stepText; end
            detail=obj.describeStep(vm);
            if string(obj.StepDetail.Text)~=detail, obj.StepDetail.Text=detail; obj.StepDetail.Tooltip=detail; end
            if isfield(vm,'Description') && strlength(vm.Description)>0
                description=string(vm.Description);
            elseif strlength(vm.SelectedId)==0
                description="自由探索世界。选择任务后，进度随实际飞行自动记录。";
            else
                description=string(vm.Name);
            end
            if string(obj.Description.Text)~=description
                obj.Description.Text=description; obj.Description.Tooltip=description;
            end
            if string(obj.Selector.Tooltip)~=description, obj.Selector.Tooltip=description; end
            obj.updateLog(auto);
            automatic=strlength(vm.SelectedId)>0 && string(vm.Strategy)~="manual" && obj.TargetAvailable && ...
                string(obj.TargetSelector.Value)==string(vm.TargetId);
            obj.AutoButton.Enable=matlab.lang.OnOffSwitchState(automatic && ~vm.Completed && ~vm.Failed && ~auto.Active);
            obj.TakeoverButton.Enable=matlab.lang.OnOffSwitchState(auto.Active);
            obj.Selector.Enable=matlab.lang.OnOffSwitchState(~auto.Active);
            obj.TargetSelector.Enable=matlab.lang.OnOffSwitchState(selected && obj.TargetAvailable && ~auto.Active);
            obj.QuickLoadButton.Enable=matlab.lang.OnOffSwitchState(hasQuick);
            obj.WarpButton.Enable=matlab.lang.OnOffSwitchState(canWarp && ~auto.Active);
        end
        function delete(obj)
            if ~obj.OwnsControls, return; end
            if isgraphics(obj.QuickSaveButton), delete(obj.QuickSaveButton.Parent); end
            delete(obj.LogTitle); delete(obj.ExecutionLog);
            if isgraphics(obj.Tab), delete(obj.Tab); end
        end
    end
    methods (Access=private)
        function text=describeStep(~,vm)
            text="选择任务以查看当前阶段";
            if isempty(vm.Steps), return; end
            states=string({vm.Steps.State});
            index=find(states=="active",1); prefix="当前阶段";
            if isempty(index)
                index=find(~ismember(states,["completed","complete","done"]),1);
                prefix="下一阶段";
            end
            if isempty(index), text="全部阶段已完成"; return; end
            if vm.Failed, prefix="未完成阶段"; end
            step=vm.Steps(index);
            text=prefix+" · "+string(step.Name);
            if isfield(step,'Description') && strlength(string(step.Description))>0
                text=text+newline+string(step.Description);
            end
        end

        function updateLog(obj,auto)
            records=[];
            if isfield(auto,'Log') && ~isempty(auto.Log), records=auto.Log; end
            if isequaln(records,obj.LastLog), return; end
            obj.LastLog=records;
            lines="等待自动执行记录"; title="执行日志";
            if ~isempty(records)
                lines=strings(numel(records),1);
                for k=1:numel(records)
                    record=records(end-k+1);
                    lines(k)=obj.logTime(record.Time)+"  ["+obj.logKind(record.Kind)+"]  "+string(record.Message);
                end
                title="执行日志 · "+string(numel(records));
            end
            % Do not reassign Value or scroll/focus the text area during
            % ordinary HUD refreshes; the player may be reading older rows.
            if ~isequal(string(obj.ExecutionLog.Value(:)),lines(:)), obj.ExecutionLog.Value=cellstr(lines); end
            if string(obj.LogTitle.Text)~=title, obj.LogTitle.Text=title; end
        end

        function selectable=configureTargets(obj,id,preferred,preserveInvalid)
            if nargin<4, preserveInvalid=false; end
            selectable=false; eligible=true(size(obj.BodyIds)); fixed="";
            index=find(string({obj.Pack.Missions.Id})==id,1);
            if ~isempty(index)
                mission=obj.Pack.Missions(index); selectable=mission.Target=="selected";
                if mission.Target=="home", fixed=obj.Pack.HomeBodyId;
                elseif ~selectable, fixed=mission.Target; end
                if mission.Strategy=="flyby"
                    eligible=ismember(obj.BodyIds,obj.FlybyBodyIds);
                end
                if fixed~="", eligible=eligible & obj.BodyIds==fixed; preferred=fixed; end
            end
            ids=obj.BodyIds(eligible); names=obj.BodyNames(eligible);
            obj.TargetAvailable=~isempty(ids);
            if isempty(ids), ids=""; names="没有可用的目标天体"; end
            if preserveInvalid && obj.TargetAvailable && id~="" && preferred~="" && ~ismember(preferred,ids)
                % A legacy selection can refer to an inapplicable root SOI.
                % Display a prompt instead of pretending its target changed.
                ids=["" ids]; names=["请选择适用目标" names]; preferred="";
            end
            if ~isequal(string(obj.TargetSelector.ItemsData),ids)
                % Clear ItemsData first so MATLAB cannot retain values from
                % a previous mission while the new target set is installed.
                obj.TargetSelector.ItemsData={};
                obj.TargetSelector.Items=cellstr(names);
                obj.TargetSelector.ItemsData=cellstr(ids);
            end
            if ~ismember(preferred,ids), preferred=ids(1); end
            obj.TargetSelector.Value=char(preferred);
            obj.TargetSelector.Enable=matlab.lang.OnOffSwitchState(selectable && obj.TargetAvailable);
        end
    end
    methods (Static,Access=private)
        function text=logTime(time)
            if ~isnumeric(time) || ~isscalar(time) || ~isfinite(time)
                text="T+—"; return;
            end
            ticks=round(max(0,time)*10);
            hours=floor(ticks/36000); minutes=floor(mod(ticks,36000)/600);
            seconds=mod(ticks,600)/10;
            text=string(sprintf('T+%02d:%02d:%04.1f',hours,minutes,seconds));
        end

        function label=logKind(kind)
            switch string(kind)
                case "control", label="控制";
                case "guidance", label="制导";
                case "navigation", label="导航";
                case "planning", label="规划";
                case "burn", label="推进";
                case "hardware", label="机构";
                case "complete", label="完成";
                case "warning", label="提示";
                otherwise, label=string(kind);
            end
        end
    end
end
