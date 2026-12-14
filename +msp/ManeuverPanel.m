classdef ManeuverPanel < handle
    %MANEUVERPANEL Native maneuver queue, selected draft and execution cues.
    % This view only formats the supplied view model and forwards actions;
    % it never propagates an orbit or writes to the simulation.
    properties (SetAccess=private)
        Tab
        ForecastTab
        DelayField
        TangentialField
        RadialField
        NormalField
        BuildButton
        AlignButton
        QueueList
        QueueStatusLabel
        QueueHintLabel
        DeleteButton
        NextButton
        ClearButton
        DetailsArea
        StatusLabel
        BurnDurationLabel
        BurnModeLabel
        WarningLabel
    end
    properties (Access=private)
        Forecast = struct()
        OwnsControls = true
        OnAction
        Colors
        QueueCount = 0
        CanEditSelection = true
    end

    methods
        function obj=ManeuverPanel(parentTabGroup,onAction,app)
            arguments
                parentTabGroup (1,1) matlab.ui.container.TabGroup
                onAction (1,1) function_handle
                app = []
            end
            obj.OnAction=onAction;
            obj.Colors=msp.palette();
            if isempty(app)
                obj.Tab=uitab(parentTabGroup,'Title','节点编辑','Tag','msp-maneuver-tab');
                obj.ForecastTab=uitab(parentTabGroup,'Title','点火预报');
                grid=uigridlayout(obj.Tab,[10 2], ...
                    'RowHeight',{0,18,'1x',26,0,24,24,24,24,28}, ...
                    'ColumnWidth',{'1x',100},'RowSpacing',3,'ColumnSpacing',8, ...
                    'Padding',[10 10 10 10],'Scrollable','off');
                title=uilabel(grid,'Text','轨道机动规划','FontWeight','bold', ...
                    'FontSize',15,'FontColor',obj.Colors.primary);
                title.Visible='off'; title.Layout.Row=1; title.Layout.Column=[1 2];
                obj.QueueStatusLabel=uilabel(grid,'Text','暂无机动节点', ...
                    'Tag','plan-queue-status','FontSize',12,'FontColor',obj.Colors.secondary);
                obj.QueueStatusLabel.Layout.Row=2; obj.QueueStatusLabel.Layout.Column=[1 2];
                obj.QueueList=uilistbox(grid,'Items',{'尚无节点'},'ItemsData',0,'Value',0, ...
                    'Multiselect','off','FontSize',12,'Tag','plan-queue', ...
                    'ValueChangedFcn',@(~,~)obj.dispatch('plan-select'));
                obj.QueueList.Layout.Row=3; obj.QueueList.Layout.Column=[1 2];
                queueButtons=uigridlayout(grid,[1 3],'ColumnWidth',{'1x','1x','1x'}, ...
                    'RowHeight',{'1x'},'Padding',[0 0 0 0],'ColumnSpacing',5);
                queueButtons.Layout.Row=4; queueButtons.Layout.Column=[1 2];
                obj.DeleteButton=uibutton(queueButtons,'Text','删除所选','Tag','plan-delete','FontSize',11, ...
                    'ButtonPushedFcn',@(~,~)obj.dispatch('plan-delete'));
                obj.NextButton=uibutton(queueButtons,'Text','转到下一节点','Tag','plan-next','FontSize',11, ...
                    'Tooltip','切换导航球与燃烧指引的执行节点；点火与油门仍由你控制。', ...
                    'ButtonPushedFcn',@(~,~)obj.dispatch('plan-next'));
                obj.ClearButton=uibutton(queueButtons,'Text','清空队列','Tag','plan-clear','FontSize',11, ...
                    'ButtonPushedFcn',@(~,~)obj.dispatch('plan-clear'));
                obj.QueueHintLabel=uilabel(grid,'Text','点地图中的未来轨道继续添加节点；选择列表中的节点编辑。', ...
                    'WordWrap','on','FontSize',11,'Tag','plan-queue-hint');
                obj.QueueHintLabel.Visible='off'; obj.QueueList.Tooltip=obj.QueueHintLabel.Text; obj.QueueHintLabel.Layout.Row=5; obj.QueueHintLabel.Layout.Column=[1 2];

                obj.DelayField=obj.addField(grid,6,'距离节点 / s','plan-delay',[0 msp.ManeuverPlanner.MaximumDelay],60);
                obj.TangentialField=obj.addField(grid,7,'顺行 Δv / m/s','plan-tangential',[-2000 2000],20);
                obj.RadialField=obj.addField(grid,8,'径向 Δv / m/s','plan-radial',[-2000 2000],0);
                obj.NormalField=obj.addField(grid,9,'法向 Δv / m/s','plan-normal',[-2000 2000],0);
                obj.DelayField.Tooltip='相对于当前模拟时刻的秒数；轨道预览会先计入前序节点的机动。';
                obj.TangentialField.Tooltip='正值沿节点处速度方向，负值逆向。';
                obj.RadialField.Tooltip='正值向轨道外侧，垂直于速度方向；负值向内侧。';
                obj.NormalField.Tooltip='正值沿轨道角动量方向，改变轨道平面的倾斜。';

                buttons=uigridlayout(grid,[1 2], ...
                    'ColumnWidth',{'1x','1x'},'RowHeight',{'1x'}, ...
                    'Padding',[0 0 0 0],'ColumnSpacing',5);
                buttons.Layout.Row=10; buttons.Layout.Column=[1 2];
                obj.BuildButton=uibutton(buttons,'Text','计算并暂停','Tag','plan-build', ...
                    'FontSize',12,'BackgroundColor',obj.Colors.primary, ...
                    'FontColor',obj.Colors.onPrimary,'ButtonPushedFcn',@(~,~)obj.dispatch('plan-build'));
                obj.AlignButton=uibutton(buttons,'Text','指向执行节点','Tag','plan-align', ...
                    'FontSize',12,'Tooltip','由有限姿态执行器转向，不自动点火或增加油门。', ...
                    'ButtonPushedFcn',@(~,~)obj.dispatch('plan-align'));
                grid=uigridlayout(obj.ForecastTab,[5 2],'RowHeight',{36,28,20,'1x',48}, ...
                    'ColumnWidth',{'1x','1x'},'RowSpacing',4,'Padding',[8 8 8 8]);
                obj.StatusLabel=uilabel(grid,'Text','','Tag','plan-status', ...
                    'WordWrap','on','FontSize',12,'FontWeight','bold');
                obj.StatusLabel.Layout.Row=1; obj.StatusLabel.Layout.Column=[1 2];
                obj.BurnDurationLabel=uilabel(grid,'Text','预计剩余燃烧  —', ...
                    'Tag','plan-burn-duration','FontSize',19,'FontWeight','bold', ...
                    'FontColor',obj.Colors.primary);
                obj.BurnDurationLabel.Layout.Row=2; obj.BurnDurationLabel.Layout.Column=[1 2];
                obj.BurnModeLabel=uilabel(grid,'Text','','Tag','plan-burn-mode', ...
                    'FontSize',11,'FontColor',obj.Colors.secondary);
                obj.BurnModeLabel.Layout.Row=3; obj.BurnModeLabel.Layout.Column=[1 2];
                obj.DetailsArea=uitextarea(grid,'Value',{'尚无机动节点。'}, ...
                    'Editable','off','Tag','plan-details','FontSize',12);
                obj.DetailsArea.Layout.Row=4; obj.DetailsArea.Layout.Column=[1 2];
                obj.WarningLabel=uilabel(grid,'Text','','Tag','plan-warning', ...
                    'WordWrap','on','FontSize',11,'FontColor',obj.Colors.warning);
                obj.WarningLabel.Layout.Row=5; obj.WarningLabel.Layout.Column=[1 2];
            else
                obj.OwnsControls=false;
                obj.Tab=app.PlanEditorTab;
                obj.QueueStatusLabel=app.PlanQueueStatusLabel;
                obj.QueueList=app.PlanQueueList;
                obj.DeleteButton=app.PlanDeleteButton;
                obj.NextButton=app.PlanNextButton;
                obj.ClearButton=app.PlanClearButton;
                obj.QueueHintLabel=app.PlanQueueHintLabel;
                obj.DelayField=app.PlanDelayField;
                obj.TangentialField=app.PlanTangentialField;
                obj.RadialField=app.PlanRadialField;
                obj.NormalField=app.PlanNormalField;
                obj.BuildButton=app.PlanBuildButton;
                obj.AlignButton=app.PlanAlignButton;
                obj.StatusLabel=app.PlanStatusLabel;
                obj.BurnDurationLabel=app.PlanBurnDurationLabel;
                obj.BurnModeLabel=app.PlanBurnModeLabel;
                obj.DetailsArea=app.PlanDetailsArea;
                obj.WarningLabel=app.PlanWarningLabel;
                for name=["PhaseLabel","TimeCaption","TimeValue","BurnValue","RemainingValue","AlignmentValue", ...
                        "ReferenceLabel","ApoapsisBeforeValue","ApoapsisValue","PeriapsisBeforeValue", ...
                        "PeriapsisValue","InclinationBeforeValue","InclinationValue","FooterLabel"]
                    obj.Forecast.(name)=app.("Forecast"+name);
                end
            end
            obj.setQueue(struct());
            obj.update(struct());
        end

        function draft=values(obj)
            draft=struct('Delay',obj.DelayField.Value,'Components', ...
                [obj.TangentialField.Value;obj.RadialField.Value;obj.NormalField.Value], ...
                'SelectedIndex',obj.QueueList.Value);
        end

        function setComponentLimit(obj,limit)
            fields=[obj.TangentialField,obj.RadialField,obj.NormalField];
            for f=fields
                f.Value=max(-limit,min(limit,f.Value));
                f.Limits=[-limit limit];
            end
        end

        function setQueue(obj,viewmodel)
            if ~isgraphics(obj.Tab), return; end
            vm=struct('Nodes',strings(0,1),'SelectedIndex',0,'ExecutionIndex',0,'CanAdvance',false, ...
                'CanEditSelected',true,'CanDeleteSelected',true);
            fields=fieldnames(viewmodel);
            for k=1:numel(fields), vm.(fields{k})=viewmodel.(fields{k}); end
            labels=obj.nodeLabels(vm.Nodes);
            count=numel(labels); selected=vm.SelectedIndex; executing=vm.ExecutionIndex;
            obj.QueueCount=count; obj.CanEditSelection=vm.CanEditSelected;
            if count==0
                items={'尚无节点'}; data=0; selected=0;
                obj.QueueStatusLabel.Text='暂无机动节点';
            else
                selected=max(1,min(count,selected));
                for k=1:count
                    prefix=string(sprintf('%02d · ',k));
                    if startsWith(labels(k),prefix), prefix=""; end
                    if k==executing, prefix="▶ "+prefix; end
                    labels(k)=prefix+labels(k);
                end
                items=cellstr(labels(:)'); data=1:count;
                obj.QueueStatusLabel.Text=string(sprintf('编辑节点 %d · 执行节点 %d',selected,executing));
                if executing<1 || executing>count
                    obj.QueueStatusLabel.Text=string(sprintf('编辑节点 %d · 队列已完成',selected));
                end
            end
            if ~isequal(obj.QueueList.Items,items) || ~isequal(obj.QueueList.ItemsData,data)
                obj.QueueList.ItemsData=[];
                obj.QueueList.Items=items;
                obj.QueueList.ItemsData=data;
            end
            obj.QueueList.Value=selected;
            obj.QueueList.Enable=matlab.lang.OnOffSwitchState(count>0);
            obj.DeleteButton.Enable=matlab.lang.OnOffSwitchState(count>0 && selected>0 && vm.CanDeleteSelected);
            obj.ClearButton.Enable=matlab.lang.OnOffSwitchState(count>0);
            obj.NextButton.Enable=matlab.lang.OnOffSwitchState(count>0 && vm.CanAdvance);
            obj.BuildButton.Text='建立并暂停';
            obj.QueueHintLabel.Text='点地图中的未来轨道继续添加节点；选择列表中的节点编辑。';
            if count>0
                obj.BuildButton.Text='更新并暂停';
                if selected~=executing && executing>0
                    obj.QueueHintLabel.Text=string(sprintf('正在编辑节点 %d；导航球与燃烧进度仍跟随执行节点 %d。',selected,executing));
                end
                if ~vm.CanEditSelected, obj.QueueHintLabel.Text='这个节点已完成；可查看记录或选择后续节点继续编辑。'; end
            end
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
            vm=struct('Available',false,'Reason',"进入大气外飞行后可规划。", ...
                'HasPlan',false,'TimeToNode',NaN,'RemainingDV',NaN, ...
                'DeliveredDV',NaN,'AlignmentDeg',NaN,'BurnSeconds',NaN,'BurnEstimateMode',"full", ...
                'BeforeApoapsis',NaN,'BeforePeriapsis',NaN, ...
                'AfterApoapsis',NaN,'AfterPeriapsis',NaN,'InclinationDeg',NaN, ...
                'Warning',"",'Status',"",'CanAlign',false, ...
                'PredictionModel',"two-body",'ReferenceName',"",'BeforeInclinationDeg',NaN,'Phase',"empty");
            fields=fieldnames(viewmodel);
            for k=1:numel(fields), vm.(fields{k})=viewmodel.(fields{k}); end
            if isfield(viewmodel,'Nodes'), obj.setQueue(viewmodel); end
            obj.updateEditor(vm,vm.HasPlan && vm.CanAlign);
            obj.updateForecast(vm);
        end

        function updateEditor(obj,vm,canAlign)
            editable=vm.Available && (obj.QueueCount==0 || obj.CanEditSelection);
            obj.BuildButton.Enable=matlab.lang.OnOffSwitchState(editable);
            fields=[obj.DelayField obj.TangentialField obj.RadialField obj.NormalField];
            for field=fields, field.Enable=matlab.lang.OnOffSwitchState(editable); end
            obj.AlignButton.Enable=matlab.lang.OnOffSwitchState(canAlign);
        end

        function updateForecast(obj,vm)
            status=string(vm.Status);
            if status==""
                if ~vm.Available, status=string(vm.Reason);
                elseif vm.HasPlan, status="节点已建立，油门由你控制。";
                else, status="调整 Δv 后计算轨道预览。";
                end
            end
            if ~obj.OwnsControls && vm.HasPlan && isfield(vm,'ExecutionIndex') && vm.ExecutionIndex>0
                status="执行节点 "+string(vm.ExecutionIndex)+" · "+status;
            end
            obj.StatusLabel.Text=status;
            obj.StatusLabel.Tooltip=status;
            obj.StatusLabel.FontColor=obj.Colors.primary;
            if ~vm.Available, obj.StatusLabel.FontColor=obj.Colors.warning; end
            obj.BurnDurationLabel.Text='预计剩余燃烧  —';
            obj.BurnModeLabel.Text='';
            if vm.HasPlan
                if isfinite(vm.BurnSeconds)
                    obj.BurnDurationLabel.Text="预计剩余燃烧  "+obj.number(vm.BurnSeconds,'%.1f')+" s";
                end
                if string(vm.BurnEstimateMode)=="current", obj.BurnModeLabel.Text='当前推力';
                else, obj.BurnModeLabel.Text='满推力预估'; end
            end
            if vm.HasPlan
                if ~isfinite(vm.TimeToNode)
                    clock="节点时刻  —";
                elseif vm.TimeToNode>=0
                    clock=string(sprintf('距节点  %.1f s',vm.TimeToNode));
                else
                    clock=string(sprintf('节点已过  %.1f s',-vm.TimeToNode));
                end
                details=[clock; ...
                    "剩余 Δv  "+obj.number(vm.RemainingDV,'%.1f')+" m/s"+ ...
                        "  · 已施加 "+obj.number(vm.DeliveredDV,'%.1f'); ...
                    "对准偏差  "+obj.number(vm.AlignmentDeg,'%.1f')+"°"; ...
                    "远地点  "+obj.height(vm.BeforeApoapsis)+" → "+obj.height(vm.AfterApoapsis); ...
                    "近地点  "+obj.height(vm.BeforePeriapsis)+" → "+obj.height(vm.AfterPeriapsis); ...
                    "预计倾角  "+obj.number(vm.InclinationDeg,'%.2f')+"°"];
            else
                details=["尚无机动节点。";"正顺行：沿节点速度方向加速"; ...
                    "正径向：垂直于速度、朝轨道外侧";"正法向：沿轨道角动量方向"];
            end
            if vm.PredictionModel=="nbody" && vm.HasPlan
                details=replace(details,["远地点","近地点","预计倾角"],["瞬时远点","瞬时近点","节点倾角"]);
            end
            instruction="自行点火，按剩余 Δv 收油。";
            modelNote="脉冲预览 · "+instruction;
            if vm.PredictionModel=="nbody"
                modelNote="多体轨迹 · 参考 "+vm.ReferenceName+newline+instruction;
            end
            warningText=string(vm.Warning);
            fullNote=modelNote;
            if warningText~="", fullNote=warningText+newline+modelNote; end
            if obj.OwnsControls
                obj.WarningLabel.Text=fullNote;
            else
                details=[details;splitlines(modelNote)];
                if warningText==""
                    obj.WarningLabel.Text=instruction;
                else
                    details=["机动警告："+warningText;details];
                    obj.WarningLabel.Text="机动警告，见上方详情。";
                end
            end
            if ~isequal(string(obj.DetailsArea.Value(:)),details(:))
                obj.DetailsArea.Value=cellstr(details(:));
            end
            obj.DetailsArea.Tooltip=strjoin(details,newline);
            obj.WarningLabel.Tooltip=fullNote;
            if ~obj.OwnsControls
                obj.showExecutionForecast(vm);
            end
        end

        function delete(obj)
            if ~obj.OwnsControls, return; end
            if ~isempty(obj.Tab) && isgraphics(obj.Tab), delete(obj.Tab); end
            if ~isempty(obj.ForecastTab) && isgraphics(obj.ForecastTab), delete(obj.ForecastTab); end
        end
    end

    methods (Access=private)
        function showExecutionForecast(obj,vm)
            f=obj.Forecast;
            auto=isfield(vm,'Automatic') && vm.Automatic;
            phase="暂无执行节点";
            if vm.HasPlan
                if auto
                    node="自动机动";
                elseif isfield(vm,'ExecutionIndex') && vm.ExecutionIndex>0
                    node="执行节点 "+string(vm.ExecutionIndex);
                else
                    node="执行节点";
                end
                switch string(vm.Phase)
                    case "invalid", status="需重建";
                    case "draft", status="待重算";
                    case "complete", status="已完成";
                    case "burn", status="燃烧中";
                    case "align", status="待对准";
                    otherwise, status="待点火";
                end
                phase=node+" · "+status;
            elseif auto
                phase="自动执行 · 无机动节点";
            end
            f.PhaseLabel.Text=phase;
            f.PhaseLabel.Tooltip=string(vm.Status);

            seconds=vm.TimeToNode;
            clockCaption="距节点";
            clockHint="距节点时刻；手动点火由你控制。";
            automaticTiming=isfield(vm,'TimeToIgnition');
            if automaticTiming
                clockCaption="距点火";
                seconds=vm.TimeToIgnition;
                clockHint="距自动驾驶计划点火时刻。";
            end
            clock="—";
            if isfinite(seconds)
                sign="T−";
                if seconds<0
                    sign="T+";
                    clockCaption="节点已过";
                    if automaticTiming, clockCaption="点火已过"; end
                end
                clock=obj.timeValue(abs(seconds));
                clockHint=clockHint+newline+sign+compose('%.1f s',abs(seconds));
            end
            if string(f.TimeCaption.Text)~=clockCaption
                f.TimeCaption.Text=clockCaption;
            end
            f.TimeValue.Text=clock;
            f.TimeValue.Tooltip=clockHint;
            f.BurnValue.Text=obj.timeValue(vm.BurnSeconds);
            burnHint="预计剩余燃烧时间";
            if vm.HasPlan
                basis="满推力"; if vm.BurnEstimateMode=="current", basis="当前推力"; end
                burnHint=basis+"估算 · "+obj.measurement(vm.BurnSeconds,'%.1f'," s");
            end
            f.BurnValue.Tooltip=burnHint;
            delta=vm.RemainingDV;
            if delta>=1000
                f.RemainingValue.Text=obj.measurement(delta/1000,'%.2f'," km/s");
            else
                f.RemainingValue.Text=obj.measurement(delta,'%.1f'," m/s");
            end
            f.RemainingValue.Tooltip="剩余 Δv："+obj.measurement(delta,'%.1f'," m/s");
            f.AlignmentValue.Text=obj.measurement(vm.AlignmentDeg,'%.1f',"°");

            title="二体预报";
            if vm.PredictionModel=="nbody", title="瞬时轨道"; end
            reference=string(vm.ReferenceName);
            fullTitle=title;
            if reference~=""
                fullTitle=title+" · "+reference;
                % Keep bilingual body names readable in the narrow instrument.
                name=reference;
                if ~isempty(regexp(char(name),'[一-龥]','once'))
                    name=regexprep(name,'\s+(?:/\s*)?[A-Za-z].*$','');
                end
                title=title+" · "+name;
            end
            f.ReferenceLabel.Text=title;
            f.ReferenceLabel.Tooltip=fullTitle;
            for orbit=["Apoapsis","Periapsis"]
                before=vm.("Before"+orbit); after=vm.("After"+orbit);
                previous=f.(orbit+"BeforeValue"); predicted=f.(orbit+"Value");
                previous.Text=obj.tableHeight(before);
                predicted.Text=obj.tableHeight(after);
                previous.Tooltip=obj.height(before);
                predicted.Tooltip=obj.height(after);
            end
            f.InclinationBeforeValue.Text=obj.measurement(vm.BeforeInclinationDeg,'%.2f',"°");
            f.InclinationValue.Text=obj.measurement(vm.InclinationDeg,'%.2f',"°");

            warning=string(vm.Warning);
            color=[.72 .78 .84];
            if warning~=""
                % Lead with the first warning; hovering reveals all notices.
                summary=regexp(char(warning),'^[^。；，]+','match','once');
                footer=string(summary);
                detail=warning; color=obj.Colors.warning;
            elseif auto
                footer="自动执行中，按 X 接管"; detail=string(vm.Status);
            elseif ~vm.HasPlan
                footer="按 N 打开机动页"; detail=string(vm.Reason);
            elseif vm.Phase=="invalid" || vm.Phase=="draft"
                footer="在机动页重新计算节点"; detail=string(vm.Status);
            elseif vm.Phase=="complete"
                footer="关闭油门，检查实际轨道"; detail=string(vm.Status);
            else
                footer="自行点火，按剩余 Δv 收油"; detail=string(vm.Status);
            end
            f.FooterLabel.Text=footer;
            f.FooterLabel.FontColor=color;
            f.FooterLabel.Tooltip=detail;
        end

        function field=addField(obj,grid,row,label,tag,limits,value)
            caption=uilabel(grid,'Text',label,'FontSize',12);
            caption.Layout.Row=row; caption.Layout.Column=1;
            action='plan-draft';
            if strcmp(tag,'plan-delay'), action='plan-delay'; end
            field=uieditfield(grid,'numeric','Limits',limits,'Value',value, ...
                'Tag',tag,'FontSize',12,'ValueDisplayFormat','%.1f', ...
                'ValueChangedFcn',@(~,~)obj.dispatch(action));
            field.Layout.Row=row; field.Layout.Column=2;
        end

        function dispatch(obj,name)
            obj.OnAction(string(name));
        end
    end

    methods (Static,Access=private)
        function labels=nodeLabels(nodes)
            if ~isstruct(nodes)
                labels=string(nodes(:)); return;
            end
            labels=strings(numel(nodes),1);
            for k=1:numel(nodes)
                node=nodes(k);
                if isfield(node,'Label')
                    labels(k)=string(node.Label);
                else
                    plan=node;
                    if isfield(node,'Plan'), plan=node.Plan; end
                    if isfield(plan,'Epoch') && isfield(plan,'DeltaVRequired')
                        labels(k)=string(sprintf('T+ %.1f s · Δv %.1f m/s',plan.Epoch,plan.DeltaVRequired));
                    else
                        labels(k)="机动节点";
                    end
                end
            end
        end

        function text=number(value,format)
            if isfinite(value), text=string(sprintf(format,value));
            else, text="—";
            end
        end

        function text=measurement(value,format,unit)
            text="—";
            if isfinite(value), text=string(sprintf(format,value))+unit; end
        end

        function text=timeValue(seconds)
            % Keep at most six display characters in either headline metric.
            if ~isfinite(seconds) || seconds<0
                text="—";
            elseif seconds<99.95
                text=compose('%.1f s',seconds);
            elseif seconds<999.5
                text=compose('%.0f s',seconds);
            elseif seconds<3600
                text=compose('%.0f min',seconds/60);
            elseif seconds<86400
                text=compose('%.1f h',seconds/3600);
            else
                days=seconds/86400;
                if days<99.95
                    text=compose('%.1f d',days);
                elseif days<9999.5
                    text=compose('%.0f d',days);
                else
                    text=regexprep(compose('%.0e',days),'e\+0*','e')+"d";
                end
            end
        end

        function text=tableHeight(metres)
            if isinf(metres) && metres>0, text="逃逸"; return; end
            if ~isfinite(metres), text="—"; return; end
            km=metres/1000;
            if abs(km)>=1e8, text=compose('%.2f亿',km/1e8);
            elseif abs(km)>=1e4, text=compose('%.2f万',km/1e4);
            else, text=msp.ManeuverPanel.measurement(km,'%.1f',""); end
        end

        function text=height(value)
            if isinf(value) && value>0, text="逃逸";
            elseif isfinite(value), text=string(sprintf('%.1f km',value/1000));
            else, text="—";
            end
        end
    end
end
