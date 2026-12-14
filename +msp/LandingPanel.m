classdef LandingPanel < handle
    %LANDINGPANEL Ground-relative descent instruments, native MATLAB UI.
    properties (SetAccess=private)
        Tab
        Mode
        InstallButton
        Values
        Status
    end
    methods
        function obj=LandingPanel(tabs,onAction)
            c=msp.palette(); obj.Tab=uitab(tabs,'Title','着陆','Tag','msp-landing');
            grid=uigridlayout(obj.Tab,[12 2],'ColumnWidth',{'1x','1x'}, ...
                'RowHeight',{28,32,48,42,42,42,42,42,42,64,34,'1x'},'Padding',[10 10 10 10],'Scrollable','on');
            title=uilabel(grid,'Text','地表接近 / LANDING','FontSize',16,'FontWeight','bold','FontColor',c.primary);
            title.Layout.Row=1; title.Layout.Column=[1 2];
            obj.Mode=uicheckbox(grid,'Text','着陆模式','Tag','landing-mode', ...
                'ValueChangedFcn',@(~,~)onAction('landing-mode'));
            obj.Mode.Layout.Row=2; obj.Mode.Layout.Column=[1 2];
            obj.Status=uilabel(grid,'Text','开启后，SAS 增加「地速反向」。','WordWrap','on');
            obj.Status.Layout.Row=3; obj.Status.Layout.Column=[1 2];
            captions={'离地高度','垂直速度','水平地速','地表速度','最大推重比','竖向制动余量'};
            obj.Values=gobjects(1,numel(captions));
            for k=1:numel(captions)
                label=uilabel(grid,'Text',captions{k}); label.Layout.Row=k+3; label.Layout.Column=1;
                obj.Values(k)=uilabel(grid,'Text','—','FontSize',20,'FontWeight','bold', ...
                    'HorizontalAlignment','right','FontColor',c.primary,'Tag',sprintf('landing-value-%d',k));
                obj.Values(k).Layout.Row=k+3; obj.Values(k).Layout.Column=2;
            end
            hint=uilabel(grid,'Text','地速以当前天体的移动与自转地表为参考。先减小水平速度，再控制下降速度。', ...
                'WordWrap','on','FontSize',12); hint.Layout.Row=10; hint.Layout.Column=[1 2];
            obj.InstallButton=uibutton(grid,'Text','装配着陆器组合','Tag','install-lander', ...
                'ButtonPushedFcn',@(~,~)onAction('install-lander'));
            obj.InstallButton.Layout.Row=11; obj.InstallButton.Layout.Column=[1 2];
        end
        function update(obj,snapshot,enabled,configurable)
            vm=msp.LandingGuidance.describe(snapshot);
            obj.Mode.Value=enabled;
            text={sprintf('%.0f m',vm.Altitude),sprintf('%+.1f m/s',vm.VerticalSpeed), ...
                sprintf('%.1f m/s',vm.HorizontalSpeed),sprintf('%.1f m/s',vm.SurfaceSpeed), ...
                sprintf('%.2f',vm.MaxTWR),sprintf('%+.0f m',vm.BrakeMargin)};
            for k=1:numel(text), obj.Values(k).Text=text{k}; end
            obj.InstallButton.Enable=matlab.lang.OnOffSwitchState(configurable);
            name=vm.BodyId;
            if isfield(snapshot,'Reference') && snapshot.Reference.Id==vm.BodyId
                name=string(snapshot.Reference.Name);
            end
            if enabled, obj.Status.Text="着陆参考："+name+" · SAS 可选地速反向";
            else, obj.Status.Text='开启后，SAS 增加「地速反向」。'; end
        end
        function delete(obj)
            if isgraphics(obj.Tab), delete(obj.Tab); end
        end
    end
end
