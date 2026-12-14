classdef TransferPanel < handle
    %TRANSFERPANEL Native transfer-window and target-encounter controls.
    % Physics, result freshness and permission to apply a node are supplied
    % by the session. This view only formats values and dispatches actions.
    properties (SetAccess=private)
        Tab
        TargetSelector
        PeriapsisField
        SearchButton
        AnalyzeButton
        DepartButton
        CaptureButton
        StatusLabel
        TransferDetails
        EncounterDetails
        HintLabel
    end
    properties (Access=private)
        OwnsControls = true
        OnAction
        Colors
        TargetIds = strings(1,0)
        TargetNames = strings(1,0)
    end

    methods
        function obj=TransferPanel(parentTabGroup,onAction,app)
            arguments
                parentTabGroup (1,1) matlab.ui.container.TabGroup
                onAction (1,1) function_handle
                app = []
            end
            obj.OnAction=onAction; obj.Colors=msp.palette();
            if isempty(app)
                obj.Tab=uitab(parentTabGroup,'Title','转移','Tag','msp-transfer-tab');
                grid=uigridlayout(obj.Tab,[13 2], ...
                    'RowHeight',{0,24,24,26,28,16,'1x',25,16,'1x',25,34,0}, ...
                    'ColumnWidth',{'1x',130},'RowSpacing',2,'ColumnSpacing',8, ...
                    'Padding',[10 10 10 10],'Scrollable','off');
                title=uilabel(grid,'Text','转移与捕获','FontSize',15,'FontWeight','bold', ...
                    'FontColor',obj.Colors.primary);
                title.Visible='off'; title.Layout.Row=1; title.Layout.Column=[1 2];
                caption=uilabel(grid,'Text','目标天体','FontSize',12);
                caption.Layout.Row=2; caption.Layout.Column=1;
                obj.TargetSelector=uidropdown(grid,'Items',{'选择目标'},'ItemsData',{'none'}, ...
                    'Tag','msp-transfer-target','FontSize',12, ...
                    'ValueChangedFcn',@(~,~)obj.dispatch('transfer-target'));
                obj.TargetSelector.Layout.Row=2; obj.TargetSelector.Layout.Column=2;
                caption=uilabel(grid,'Text','目标近点高度 / km','FontSize',12);
                caption.Layout.Row=3; caption.Layout.Column=1;
                obj.PeriapsisField=uieditfield(grid,'numeric','Limits',[1 10000], ...
                    'Value',20,'ValueDisplayFormat','%.1f','FontSize',12, ...
                    'Tag','msp-transfer-periapsis', ...
                    'Tooltip','希望飞掠目标天体时的近点高度。', ...
                    'ValueChangedFcn',@(~,~)obj.dispatch('transfer-draft'));
                obj.PeriapsisField.Layout.Row=3; obj.PeriapsisField.Layout.Column=2;

                actions=uigridlayout(grid,[1 2],'ColumnWidth',{'1x','1x'}, ...
                    'RowHeight',{'1x'},'Padding',[0 0 0 0],'ColumnSpacing',7);
                actions.Layout.Row=4; actions.Layout.Column=[1 2];
                obj.SearchButton=uibutton(actions,'Text','搜索转移窗口','Tag','msp-transfer-search', ...
                    'FontSize',12,'BackgroundColor',obj.Colors.primary,'FontColor',obj.Colors.onPrimary, ...
                    'ButtonPushedFcn',@(~,~)obj.dispatch('transfer-search'));
                obj.AnalyzeButton=uibutton(actions,'Text','预测目标交会','Tag','msp-transfer-analyze', ...
                    'FontSize',12,'ButtonPushedFcn',@(~,~)obj.dispatch('transfer-analyze'));
                obj.StatusLabel=uilabel(grid,'Text','选择目标，搜索下一次出发机会。', ...
                    'WordWrap','on','FontSize',12,'FontWeight','bold','Tag','msp-transfer-status', ...
                    'FontColor',obj.Colors.primary);
                obj.StatusLabel.Layout.Row=5; obj.StatusLabel.Layout.Column=[1 2];

                heading=uilabel(grid,'Text','出发方案','FontSize',12,'FontWeight','bold', ...
                    'FontColor',obj.Colors.secondary);
                heading.Layout.Row=6; heading.Layout.Column=[1 2];
                obj.TransferDetails=uitextarea(grid,'Editable','off','FontSize',12, ...
                    'Tag','msp-transfer-details','Value',{'等待搜索转移窗口。'});
                obj.TransferDetails.Layout.Row=7; obj.TransferDetails.Layout.Column=[1 2];
                obj.DepartButton=uibutton(grid,'Text','建立出发节点','Tag','msp-transfer-depart', ...
                    'FontSize',12,'ButtonPushedFcn',@(~,~)obj.dispatch('transfer-depart'));
                obj.DepartButton.Layout.Row=8; obj.DepartButton.Layout.Column=[1 2];

                heading=uilabel(grid,'Text','抵达目标','FontSize',12,'FontWeight','bold', ...
                    'FontColor',obj.Colors.secondary);
                heading.Layout.Row=9; heading.Layout.Column=[1 2];
                obj.EncounterDetails=uitextarea(grid,'Editable','off','FontSize',12, ...
                    'Tag','msp-transfer-encounter','Value',{'等待交会预测。'});
                obj.EncounterDetails.Layout.Row=10; obj.EncounterDetails.Layout.Column=[1 2];
                obj.CaptureButton=uibutton(grid,'Text','建立捕获节点','Tag','msp-transfer-capture', ...
                    'FontSize',12,'ButtonPushedFcn',@(~,~)obj.dispatch('transfer-capture'));
                obj.CaptureButton.Layout.Row=11; obj.CaptureButton.Layout.Column=[1 2];
                obj.HintLabel=uilabel(grid,'Text','','WordWrap','on','FontSize',11, ...
                    'FontColor',obj.Colors.warning,'Tag','msp-transfer-hint');
                obj.HintLabel.Layout.Row=12; obj.HintLabel.Layout.Column=[1 2];
            else
                obj.OwnsControls=false;
                obj.Tab=app.TransferPlanningTab;
                obj.TargetSelector=app.TransferTargetSelector;
                obj.PeriapsisField=app.TransferPeriapsisField;
                obj.SearchButton=app.TransferSearchButton;
                obj.AnalyzeButton=app.TransferAnalyzeButton;
                obj.StatusLabel=app.TransferStatusLabel;
                obj.TransferDetails=app.TransferTransferDetails;
                obj.DepartButton=app.TransferDepartButton;
                obj.EncounterDetails=app.TransferEncounterDetails;
                obj.CaptureButton=app.TransferCaptureButton;
                obj.HintLabel=app.TransferHintLabel;
            end
            obj.update(struct());
        end

        function setTargets(obj,snapshot)
            if ~isgraphics(obj.Tab), return; end
            world=snapshot.World;
            if isfield(world,'System')
                ids=string({world.System.Bodies.Id});
                names=string({world.System.Bodies.Name});
                homeId=string(world.System.HomeBodyId);
            else
                homeId=msp.ReferenceFrame.homeId(world);
                ids=homeId; names=string(world.Name);
            end
            if isequal(ids,obj.TargetIds) && isequal(names,obj.TargetNames), return; end
            previous=string(obj.TargetSelector.Value);
            firstLoad=isempty(obj.TargetIds);
            obj.TargetIds=ids; obj.TargetNames=names;
            selected=find(ids==previous,1);
            if firstLoad || isempty(selected)
                selected=find(ids~=homeId,1);
                if isempty(selected), selected=1; end
            end
            obj.TargetSelector.ItemsData={};
            obj.TargetSelector.Items=cellstr(names);
            obj.TargetSelector.ItemsData=cellstr(ids);
            obj.TargetSelector.Value=char(ids(selected));
        end

        function draft=values(obj)
            draft=struct('TargetId',string(obj.TargetSelector.Value), ...
                'PeriapsisAltitude',1000*obj.PeriapsisField.Value);
        end

        function select(obj)
            if ~isgraphics(obj.Tab), return; end
            group=obj.Tab.Parent;
            group.SelectedTab=obj.Tab;
            if obj.OwnsControls
                % Standalone panels may be embedded inside another tab.
                outer=ancestor(group,'uitab');
                if ~isempty(outer), outer.Parent.SelectedTab=outer; end
            end
        end

        function update(obj,viewmodel)
            if ~isgraphics(obj.Tab), return; end
            vm=struct('CanSearch',false,'CanAnalyze',false,'CanDepart',false, ...
                'CanCapture',false,'Busy',false,'Stale',false,'HasNode',false, ...
                'Status',"选择目标，搜索下一次出发机会。", ...
                'Hint',"建立节点后由你控制姿态和点火。", ...
                'HohmannTime',NaN,'HohmannDepartureDV',NaN,'HohmannArrivalDV',NaN, ...
                'DepartureIn',NaN,'DepartureDV',NaN,'FlightTime',NaN, ...
                'EncounterStatus',"尚未预测",'ClosestIn',NaN,'ClosestAltitude',NaN, ...
                'ClosestLabel',"最近接近高度", ...
                'RelativeSpeed',NaN,'CaptureDV',NaN,'CircularizationDV',NaN, ...
                'EncounterSource',"当前滑行");
            fields=fieldnames(viewmodel);
            for k=1:numel(fields), vm.(fields{k})=viewmodel.(fields{k}); end
            ready=~vm.Busy && ~isempty(obj.TargetIds);
            obj.SearchButton.Enable=matlab.lang.OnOffSwitchState(ready && vm.CanSearch);
            obj.AnalyzeButton.Enable=matlab.lang.OnOffSwitchState(ready && vm.CanAnalyze);
            obj.DepartButton.Enable=matlab.lang.OnOffSwitchState(ready && ~vm.Stale && vm.CanDepart);
            obj.CaptureButton.Enable=matlab.lang.OnOffSwitchState(ready && ~vm.Stale && vm.CanCapture);
            obj.TargetSelector.Enable=matlab.lang.OnOffSwitchState(~vm.Busy);
            obj.PeriapsisField.Enable=matlab.lang.OnOffSwitchState(~vm.Busy);
            if vm.HasNode
                obj.DepartButton.Text='替换为出发节点';
                obj.CaptureButton.Text='替换为捕获节点';
            else
                obj.DepartButton.Text='建立出发节点';
                obj.CaptureButton.Text='建立捕获节点';
            end
            obj.StatusLabel.Text=char(vm.Status);
            obj.StatusLabel.FontColor=obj.Colors.primary;
            if vm.Stale, obj.StatusLabel.FontColor=obj.Colors.warning;
            elseif vm.Busy, obj.StatusLabel.FontColor=obj.Colors.secondary; end
            obj.HintLabel.Text=char(vm.Hint);
            transfer=["霍曼出发基准 Δv  "+obj.number(vm.HohmannDepartureDV)+" m/s"; ...
                "绕父天体圆化基准 Δv  "+obj.number(vm.HohmannArrivalDV)+" m/s"; ...
                "基准飞行时间  "+obj.duration(vm.HohmannTime); ...
                "距出发节点  "+obj.countdown(vm.DepartureIn); ...
                "出发 Δv  "+obj.number(vm.DepartureDV)+" m/s"; ...
                "预计飞行时间  "+obj.duration(vm.FlightTime)];
            obj.TransferDetails.Value=cellstr(transfer);
            encounter=[string(vm.EncounterSource)+" · "+string(vm.EncounterStatus); ...
                "最近接近  "+obj.countdown(vm.ClosestIn); ...
                string(vm.ClosestLabel)+"  "+obj.number(vm.ClosestAltitude/1000)+" km"; ...
                "目标相对速度  "+obj.number(vm.RelativeSpeed)+" m/s"; ...
                "捕获估算 Δv  "+obj.number(vm.CaptureDV)+" m/s"; ...
                "圆化估算 Δv  "+obj.number(vm.CircularizationDV)+" m/s"];
            obj.EncounterDetails.Value=cellstr(encounter);
        end

        function delete(obj)
            if ~obj.OwnsControls, return; end
            if ~isempty(obj.Tab) && isgraphics(obj.Tab), delete(obj.Tab); end
        end
    end

    methods
        function dispatch(obj,action)
            % Prevent a computed node being applied between a local edit
            % and the session's next refresh, including programmatic tests.
            if ismember(string(action),["transfer-target","transfer-draft"])
                obj.DepartButton.Enable='off'; obj.CaptureButton.Enable='off';
            end
            obj.OnAction(string(action));
        end
    end

    methods (Static,Access=private)
        function text=number(value)
            text="—";
            if isnumeric(value) && isscalar(value) && isfinite(value)
                text=string(sprintf('%.1f',value));
            end
        end

        function text=duration(seconds)
            text="—";
            if ~isnumeric(seconds) || ~isscalar(seconds) || ~isfinite(seconds) || seconds<0, return; end
            if seconds>=3600
                text=string(sprintf('%.2f h',seconds/3600));
            elseif seconds>=60
                text=string(sprintf('%.1f min',seconds/60));
            else
                text=string(sprintf('%.1f s',seconds));
            end
        end

        function text=countdown(seconds)
            text="—";
            if ~isnumeric(seconds) || ~isscalar(seconds) || ~isfinite(seconds), return; end
            if seconds>=0, text="T−"+msp.TransferPanel.duration(seconds);
            else, text="已过 "+msp.TransferPanel.duration(-seconds); end
        end
    end
end
