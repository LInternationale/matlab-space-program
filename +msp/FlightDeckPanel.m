classdef FlightDeckPanel < handle
    %FLIGHTDECKPANEL Compact orbit/landing guidance beside the navigation ball.
    % Existing maneuver controls retain their handles and callbacks. Only the
    % visible content changes; readouts never modify the physical flight.
    properties (SetAccess=private)
        Root
        ModeSwitch
        LandingGrid
        ReferenceLabel
        Values
        StateLabel
    end
    properties (Access=private)
        Parent
        OrbitGrid
        OriginalRows
        PlannerButton
        PlannerRow
        PlannerColumn
        HiddenHeadings = gobjects(0)
        OriginalHeadingVisibility = strings(0)
        Colors
        CurrentMode = ""
        Closed = false
    end
    methods
        function obj=FlightDeckPanel(parent,orbitGrid,onAction,plannerButton,app)
            if nargin>=5
                obj.OrbitGrid=orbitGrid;
                obj.Colors=msp.palette();
                obj.Root=app.FlightDeckGrid;
                obj.ModeSwitch=app.DeckModeSwitch;
                obj.LandingGrid=app.LandingDeckGrid;
                obj.ReferenceLabel=app.LandingReference;
                obj.StateLabel=app.LandingDeckState;
                for name=["Altitude","VerticalSpeed","HorizontalSpeed","SurfaceSpeed","MaxTWR","BrakeMargin"]
                    obj.Values.(name)=app.("Landing"+name+"Value");
                end
                obj.CurrentMode="orbit";
                return
            end
            obj.Parent=parent; obj.OrbitGrid=orbitGrid; obj.Colors=msp.palette();
            obj.OriginalRows=orbitGrid.RowHeight;
            obj.PlannerButton=plannerButton;
            obj.PlannerRow=plannerButton.Layout.Row;
            obj.PlannerColumn=plannerButton.Layout.Column;
            for child=orbitGrid.Children(:)'
                if isa(child,'matlab.ui.control.Label') && isequal(child.Layout.Row,1)
                    obj.HiddenHeadings(end+1)=child;
                    obj.OriginalHeadingVisibility(end+1)=string(child.Visible);
                    child.Visible='off';
                end
            end
            obj.Root=uigridlayout(parent,[2 1],'RowHeight',{'1x',28}, ...
                'ColumnWidth',{'1x'},'Padding',[0 8 0 0],'RowSpacing',4, ...
                'Tag','msp-flight-deck');
            orbitGrid.Parent=obj.Root; orbitGrid.Layout.Row=1; orbitGrid.Layout.Column=1;
            % Both modes share the same footer and the original planner callback.
            footer=uigridlayout(obj.Root,[1 2],'ColumnWidth',{'1x',98}, ...
                'Padding',[4 0 4 0],'ColumnSpacing',6);
            footer.Layout.Row=2; footer.Layout.Column=1;
            plannerButton.Parent=footer; plannerButton.Layout.Row=1; plannerButton.Layout.Column=1;
            rows=obj.OriginalRows(1:end-1); rows{1}=0; orbitGrid.RowHeight=rows;
            obj.ModeSwitch=uiswitch(footer,'slider','Items',{'轨道','着陆'}, ...
                'ItemsData',{'orbit','landing'},'Value','orbit','FontSize',11, ...
                'Tag','deck-mode-switch','Tooltip','切换轨道仪表和着陆仪表', ...
                'ValueChangedFcn',@(~,~)obj.selectionChanged(onAction));
            obj.ModeSwitch.Layout.Row=1; obj.ModeSwitch.Layout.Column=2;
            obj.LandingGrid=uigridlayout(obj.Root,[8 2], ...
                'RowHeight',{18,25,25,25,25,25,25,'1x'}, ...
                'ColumnWidth',{58,'1x'},'RowSpacing',4,'ColumnSpacing',4, ...
                'Padding',[4 4 4 4],'Visible','off','Tag','msp-landing-deck');
            % Keep both decks in a full-size cell so hiding the orbit deck
            % never collapses its existing progress-axis canvas to zero.
            obj.LandingGrid.Layout.Row=1; obj.LandingGrid.Layout.Column=1;
            obj.ReferenceLabel=uilabel(obj.LandingGrid,'Text','地表参考', ...
                'FontSize',11,'FontWeight','bold','FontColor',obj.Colors.primary, ...
                'Tag','msp-landing-reference');
            obj.ReferenceLabel.Layout.Row=1; obj.ReferenceLabel.Layout.Column=[1 2];
            names={'Altitude','VerticalSpeed','HorizontalSpeed','SurfaceSpeed','MaxTWR','BrakeMargin'};
            captions={'离地高度','垂直地速','水平地速','总地速','最大推重比','制动余量'};
            obj.Values=struct();
            for k=1:numel(names)
                caption=uilabel(obj.LandingGrid,'Text',captions{k},'FontSize',10, ...
                    'FontColor',[.67 .73 .78]);
                caption.Layout.Row=k+1; caption.Layout.Column=1;
                value=uilabel(obj.LandingGrid,'Text','—','FontSize',14,'FontName','Menlo', ...
                    'HorizontalAlignment','right','FontColor',[.9 .93 .95], ...
                    'Tag',"msp-landing-"+string(names{k}));
                value.Layout.Row=k+1; value.Layout.Column=2;
                obj.Values.(names{k})=value;
            end
            obj.Values.BrakeMargin.Tooltip='当前高度减去满推力竖向刹停距离。';
            obj.StateLabel=uilabel(obj.LandingGrid,'Text','地速反向可辅助减速', ...
                'FontSize',10,'WordWrap','on','FontColor',[.67 .73 .78], ...
                'VerticalAlignment','top','Tag','msp-landing-state');
            obj.StateLabel.Layout.Row=8; obj.StateLabel.Layout.Column=[1 2];
            obj.setMode(false);
        end

        function setMode(obj,landing)
            if obj.Closed, return; end
            mode="orbit";
            if landing, mode="landing"; end
            if string(obj.ModeSwitch.Value)~=mode, obj.ModeSwitch.Value=char(mode); end
            if obj.CurrentMode==mode, return; end
            obj.CurrentMode=mode;
            if landing
                obj.OrbitGrid.Visible='off';
                obj.LandingGrid.Visible='on';
            else
                obj.LandingGrid.Visible='off';
                obj.OrbitGrid.Visible='on';
            end
        end

        function mode=getMode(obj)
            mode="orbit";
            if ~obj.Closed, mode=string(obj.ModeSwitch.Value); end
        end

        function update(obj,snapshot)
            if obj.Closed || obj.CurrentMode~="landing", return; end
            vm=msp.LandingGuidance.describe(snapshot);
            text=struct('Altitude',msp.FlightDeckPanel.distance(vm.Altitude,false), ...
                'VerticalSpeed',msp.FlightDeckPanel.speed(vm.VerticalSpeed,true), ...
                'HorizontalSpeed',msp.FlightDeckPanel.speed(vm.HorizontalSpeed,false), ...
                'SurfaceSpeed',msp.FlightDeckPanel.speed(vm.SurfaceSpeed,false), ...
                'MaxTWR',string(sprintf('%.2f',vm.MaxTWR)), ...
                'BrakeMargin',msp.FlightDeckPanel.distance(vm.BrakeMargin,true));
            for name=string(fieldnames(text))'
                label=obj.Values.(name);
                if string(label.Text)~=text.(name), label.Text=text.(name); end
            end
            if string(obj.ReferenceLabel.Text)~=string(vm.BodyName)
                obj.ReferenceLabel.Text=string(vm.BodyName);
                obj.ReferenceLabel.Tooltip=string(vm.BodyName);
            end
            state="地速反向可辅助减速"; color=[.67 .73 .78];
            marginColor=[.9 .93 .95];
            if snapshot.State.phase=="landed"
                state="已安全着陆"; color=obj.Colors.success;
            elseif snapshot.State.phase=="crashed"
                state="接地失败"; color=obj.Colors.error;
            elseif vm.MaxThrust<=0
                state="当前级无可用主推力"; color=obj.Colors.warning;
            elseif vm.MaxTWR<=1
                state="推重比不足 1"; color=obj.Colors.warning;
            elseif vm.BrakeMargin<0 && vm.VerticalSpeed<0
                state="竖向制动余量不足"; color=obj.Colors.error;
                marginColor=obj.Colors.error;
            end
            if string(obj.StateLabel.Text)~=state, obj.StateLabel.Text=state; end
            if ~isequal(obj.StateLabel.FontColor,color), obj.StateLabel.FontColor=color; end
            if ~isequal(obj.Values.BrakeMargin.FontColor,marginColor)
                obj.Values.BrakeMargin.FontColor=marginColor;
            end
        end

        function delete(obj)
            if obj.Closed, return; end
            obj.Closed=true;
            if isempty(obj.Parent)
                % The App Designer component tree belongs to the application.
                return
            end
            if isgraphics(obj.OrbitGrid) && isgraphics(obj.Parent)
                obj.OrbitGrid.Parent=obj.Parent;
                obj.OrbitGrid.RowHeight=obj.OriginalRows;
                obj.OrbitGrid.Visible='on';
                if isgraphics(obj.PlannerButton)
                    obj.PlannerButton.Parent=obj.OrbitGrid;
                    obj.PlannerButton.Layout.Row=obj.PlannerRow;
                    obj.PlannerButton.Layout.Column=obj.PlannerColumn;
                end
                for k=1:numel(obj.HiddenHeadings)
                    if isgraphics(obj.HiddenHeadings(k))
                        obj.HiddenHeadings(k).Visible=char(obj.OriginalHeadingVisibility(k));
                    end
                end
            end
            if isgraphics(obj.Root), delete(obj.Root); end
        end
    end
    methods (Access=private)
        function selectionChanged(obj,onAction)
            obj.setMode(obj.getMode()=="landing");
            onAction('deck-mode');
        end

    end
    methods (Static,Access=private)
        function text=distance(value,signed)
            if ~isfinite(value), text="—"; return; end
            unit='m'; decimals=0;
            if abs(value)>=1000, value=value/1000; unit='km'; decimals=1;
            elseif abs(value)<100, decimals=1; end
            pattern='%.*f %s';
            if signed, pattern='%+.*f %s'; end
            text=string(sprintf(pattern,decimals,value,unit));
        end
        function text=speed(value,signed)
            if ~isfinite(value), text="—"; return; end
            unit='m/s'; decimals=1;
            if abs(value)>=1000, value=value/1000; unit='km/s'; decimals=2; end
            pattern='%.*f %s';
            if signed, pattern='%+.*f %s'; end
            text=string(sprintf(pattern,decimals,value,unit));
        end
    end
end
