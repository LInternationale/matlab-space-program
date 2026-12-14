classdef GameSession < handle
    %GAMESESSION Connect native App Designer controls to the flight model.
    % UI state belongs here; the model has no graphics or timer dependency.
    properties (SetAccess=private)
        Model
        Running = false
        LastError = ""
        FrameMilliseconds = 0
        Screen = "assembly"
        Maneuver
        PlannerPanel
        StagingPanel
        WorldInfo
        Transfer
        TransferPanel
        SASMode = "hold"
        Missions
        MissionPanel
        LandingPanel
        FlightDeck
        Autopilot
        LandingMode = false
    end
    properties (Access=private)
        App
        Renderer
        Instruments
        Propulsion
        TelemetryPanel
        ManeuverMeter
        Loop
        Clock
        Dirty = true
        Closed = false
        Keys = strings(0,1)
        LatchedActions = strings(0,1)
        KeyClock
        Log = strings(0,1)
        LastMessage = ""
        LastPhase = "pad"
        Dragging = false
        NodeDragging = false
        NodeDragEpoch = NaN
        MousePoint = [0 0]
        MouseClock
        AppliedWarp = 1
        Notice = ""
        ThrottleKeys = strings(0,1)
        ThrottleClock
        FlightCameraMode = "chase"
        Tutorial
        CameraPanel
        CameraBar
        CameraMinimized = false
        CameraRenderer
        CameraClock
        CameraControlsView = "flight"
        MapActionButton
        MapAction = ""
        MapActionEpoch = NaN
        PointerKind = ""
        PressPoint = [0 0]
        ClickEpoch = NaN
        EpochDragging = false
        NodeExpanded = true
        TransferBusy = false
        Upgrading = false
        AutoPlanning = false
        AutoOutput = struct()
        GroundButton
        CraftPreset
        HeldSequence = []
        BranchIndex = 0
        DragPart = ""
        WorkshopDirty = false
        WorkshopPanel
        WorkshopPages
        WorkshopNotice
        QuickFile = ""
        WarpTarget = NaN
        UIBusy = 0
        Refreshing = false
        HUDClock
        SASButtonState = strings(0,1)
        ProgressStates = strings(0,1)
        DragDraft = []
        ForecastConnected = false
    end
    methods
        function obj=GameSession(app)
            obj.App=app;
            definition=msp.startupWorld();
            if string(definition.Dynamics.Ephemeris)=="nbody"
                msp.NBodyEphemeris.precompute(definition,definition.Numerics.PrecomputeSeconds);
            end
            msp.WorldSurface.clearCache();
            craft=struct();
            if isfield(definition.Launch,'Parts')
                craft=msp.assembleAxial(definition.Launch.Parts);
            end
            obj.Model=msp.Simulation(msp.WorldDefinition.flightWorld(definition),craft);
            obj.WorldInfo=msp.WorldInfoPanel(app.WorldTab,@()obj.Tutorial.Guide.performed("world-selected"),app);
            obj.Maneuver=msp.ManeuverQueue();
            obj.WorkshopNotice=app.WorkshopNotice;
            obj.WorkshopPages=app.WorkshopPages;
            obj.PlannerPanel=msp.ManeuverPanel(app.SideTabs,@(name)obj.action(name),app);
            obj.Transfer=msp.TransferGuidance();
            obj.TransferPanel=msp.TransferPanel(app.SideTabs,@(name)obj.action(name),app);
            obj.StagingPanel=msp.StagingPanel(app.StageQueuePanel,@()obj.action('stage'),app);
            obj.Renderer=msp.SceneRenderer.fromDesign(app.SceneAxes,app.SceneBackgroundAxes,false);
            obj.CameraBar=app.CameraBar;
            obj.CameraPanel=app.CameraPanel;
            obj.Renderer.setMapInsets(obj.CameraBar,obj.CameraPanel);
            obj.MapActionButton=app.MapActionButton;
            obj.Instruments=msp.FlightInstruments(app.NavAxes,true);
            obj.TelemetryPanel=msp.TelemetryPanel(app);
            obj.Propulsion=msp.PropulsionInstruments(app.PropulsionAxes,true);
            obj.ManeuverMeter=msp.ManeuverMeter(app.ManeuverProgressAxes,true);
            obj.ensureMissionSystem();
            obj.syncConfiguration(false);
            obj.Clock=tic; obj.KeyClock=tic; obj.MouseClock=tic;
            obj.refresh();
            obj.Tutorial=msp.AIHelpAssistant(app,obj);
            obj.Tutorial.refresh();
            obj.Loop=timer('Name','MSP native flight loop','ExecutionMode','fixedRate', ...
                'BusyMode','drop','Period',.05,'TimerFcn',@(~,~)obj.tick(), ...
                'ErrorFcn',@(~,~)obj.haltOnError('Flight loop failed.'));
            start(obj.Loop);
        end

        function tick(obj)
            if obj.Closed || ~isvalid(obj.App.UIFigure) || obj.UIBusy>0 || obj.Refreshing, return; end
            if ~obj.ensureQueue(), return; end
            obj.ensureMissionSystem();
            elapsed=toc(obj.Clock); obj.Clock=tic;
            if toc(obj.KeyClock)>.6, obj.Keys=strings(0,1); end
            try
                obj.Tutorial.Guide.poll();
                obj.adjustThrottle();
                snapshot=[];
                if obj.Running && ~obj.AutoPlanning
                    if obj.Autopilot.Active
                        obj.advanceAutomaticFrame(min(elapsed,.1));
                    else
                        controls=obj.readControls();
                        warp=str2double(obj.App.WarpDropDown.Value);
                        tel=obj.Model.telemetry();
                        if tel.environmentAltitude<tel.environmentAtmosphereHeight || controls.throttle>0 || controls.sas=="ascent"
                            warp=min(warp,5);
                            obj.WarpTarget=NaN;
                        end
                        if tel.environmentAltitude<100, warp=1; end
                        dt=min(elapsed,.1)*warp;
                        if isfinite(obj.WarpTarget)
                            remaining=obj.WarpTarget-obj.Model.State.t;
                            dt=min(dt,max(0,remaining));
                            if remaining<=1e-6
                                obj.Running=false; obj.WarpTarget=NaN;
                                obj.App.WarpDropDown.Value='1';
                                obj.Notice="已到达节点前 10 秒，飞行暂停。";
                            end
                        end
                        obj.AppliedWarp=warp;
                        if dt>0, obj.Model.step(dt,controls); end
                    end
                    snapshot=obj.Model.snapshot();
                    obj.Missions.update(snapshot);
                    obj.Dirty=true;
                    if any(obj.Model.State.phase==["landed","crashed"])
                        if obj.Autopilot.Active
                            obj.AutoOutput=obj.Autopilot.update(snapshot,0);
                            obj.Notice=obj.AutoOutput.Status;
                        end
                        obj.Running=false;
                        obj.Keys=strings(0,1);
                    end
                end
                if obj.Dirty || obj.Renderer.needsRefresh()
                    % Callbacks delivered by drawnow may request a newer frame.
                    obj.Dirty=false;
                    t=tic; obj.refresh(false,snapshot);
                    obj.FrameMilliseconds=.9*obj.FrameMilliseconds+.1*1000*toc(t);
                end
            catch ex
                obj.haltOnError(getReport(ex,'basic','hyperlinks','off'));
            end
        end

        function action(obj,name)
            if obj.Closed, return; end
            obj.UIBusy=obj.UIBusy+1;
            cleanup=onCleanup(@()obj.finishUIAction());
            if ~obj.ensureQueue(), return; end
            obj.ensureMissionSystem();
            if obj.TransferBusy, return; end
            name=string(name);
            if obj.Autopilot.Active && (startsWith(name,"sas-") || ...
                    ismember(name,["stage","ignite","chute","fairing","rcs","plan-align","plan-build","reset","hangar","load","quickload","warp-node"]))
                obj.stopAutomatic("已手动接管。");
            end
            if (obj.NodeDragging || obj.EpochDragging) && ismember(string(name),["left","right","up","down","near","far"])
                return;
            end
            obj.hideMapAction();
            if ismember(string(name),["stage","ignite","chute","reset","hangar","plan-build","plan-clear","load"])
                obj.cancelMapPointer();
            end
            try
                if ~ismember(name,["left","right","up","down","near","far"])
                    brief=msp.FlightDirector.describe(obj.Model.snapshot());
                end
                obj.Notice="";
                if startsWith(string(name),'sas-')
                    mode=extractAfter(string(name),'sas-');
                    if mode=="maneuver"
                        obj.action('plan-align'); return;
                    end
                    if ~ismember(mode,["hold","manual","prograde","retrograde", ...
                            "normal","antinormal","radial","antiradial","ascent","surface-retrograde"]), return; end
                    if mode=="surface-retrograde" && ~obj.LandingMode, return; end
                    if obj.Screen=="debrief", return; end
                    obj.SASMode=char(mode); obj.change();
                    obj.Tutorial.Guide.performed(name); return;
                end
                switch string(name)
                    case {"landing-mode","deck-mode"}
                        obj.setLandingMode(obj.FlightDeck.getMode()=="landing");
                        if obj.LandingMode, obj.Tutorial.Guide.performed("landing-selected"); end
                    case {"install-lander","craft-preset"}
                        if obj.Screen~="assembly"
                            obj.showNotice('请返回装配间后更换航天器组合。'); return;
                        end
                        kind="lander";
                        if name=="craft-preset", kind=string(obj.CraftPreset.Value); end
                        if kind=="lander", craft=msp.LandingModule.install();
                        elseif kind=="heavy", craft=msp.blueGhostCraft();
                        else, base=msp.Simulation(obj.Model.World); craft=base.Craft; end
                        obj.Model.configure(craft); obj.Running=false;
                        obj.clearFlight(); obj.syncConfiguration();
                        obj.setLandingMode(isfield(craft,'Lander'));
                    case {"mission-select","mission-target"}
                        if obj.Autopilot.Active
                            obj.showNotice('手动接管后可以更换任务。'); return;
                        end
                        value=obj.MissionPanel.values();
                        obj.Missions.select(value.Id,value.TargetId,obj.Model.snapshot());
                    case "mission-auto"
                        obj.startAutomatic();
                    case "mission-takeover"
                        obj.stopAutomatic("已手动接管。");
                    case "quicksave"
                        checkpoint=obj.checkpoint();
                        folder=fileparts(obj.QuickFile);
                        if ~isfolder(folder), mkdir(folder); end
                        save(obj.QuickFile,'checkpoint');
                        obj.Notice="飞行、机动队列和任务进度已快速保存。";
                    case "quickload"
                        if ~isfile(obj.QuickFile), obj.showNotice('尚无快速存档。'); return; end
                        data=load(obj.QuickFile,'checkpoint');
                        if ~isfield(data,'checkpoint'), error('msp:Save','快速存档不完整。'); end
                        obj.restoreCheckpoint(data.checkpoint);
                        obj.Notice="快速恢复完成，飞行已暂停。按 P 继续。";
                    case "warp-node"
                        plan=obj.Maneuver.ExecutionPlan;
                        if isempty(plan) || plan.Epoch<=obj.Model.State.t+10 || obj.Screen~="flight"
                            obj.showNotice('需要一个距离现在超过 10 秒的执行节点。'); return;
                        end
                        obj.WarpTarget=plan.Epoch-10; obj.App.ThrottleSlider.Value=0;
                        if strcmp(obj.SASMode,'ascent'), obj.SASMode='hold'; end
                        obj.App.WarpDropDown.Value='100'; obj.Running=true;
                        obj.Notice="加速至节点前 10 秒。";
                    case {"transfer-search","transfer-analyze"}
                        obj.computeTransfer(string(name));
                    case {"transfer-depart","transfer-capture"}
                        obj.applyTransfer(string(name));
                    case {"transfer-target","transfer-draft"}
                        obj.Renderer.setEncounter([]);
                    case "primary"
                        if ismember(obj.Screen,["assembly","launchpad"])
                            obj.action('launch');
                        elseif obj.Screen=="debrief"
                            obj.action('reset');
                        elseif ismember(brief.PrimaryAction,["stage","chute","ignite"])
                            obj.action(brief.PrimaryAction);
                        end
                        return;
                    case "launch"
                        if ~ismember(obj.Screen,["assembly","launchpad"]) || ~brief.Allowed.Launch
                            obj.showNotice(brief.Reasons.Launch); return;
                        end
                        if obj.hasPendingConfiguration()
                            obj.showNotice('配置尚未应用：请先应用火箭或天体设置。'); return;
                        end
                        if obj.Screen=="assembly"
                            if obj.WorkshopDirty
                                craft=getappdata(obj.WorkshopPanel,'DraftCraft');
                                if isempty(craft)
                                    obj.showNotice(getappdata(obj.WorkshopPanel,'DraftError')); return;
                                end
                                obj.closeWorkshop(craft);
                            end
                            obj.Tutorial.Guide.performed("launch");
                            obj.Screen="launchpad"; obj.App.ViewDropDown.Value='flight';
                            obj.App.SideTabs.SelectedTab=obj.App.CraftTab;
                            obj.showNotice('发射台就绪。选择姿态辅助，准备好后点火。'); return;
                        end
                        obj.Model.launch(); obj.Running=true;
                        obj.Screen="flight";
                        if obj.App.ThrottleSlider.Value==0, obj.App.ThrottleSlider.Value=100; end
                    case "pause"
                        if obj.NodeDragging || obj.EpochDragging
                            obj.showNotice('先松开机动手柄，再继续飞行。'); return;
                        end
                        if (brief.Allowed.Pause || obj.Autopilot.Active) && obj.Screen=="flight"
                            obj.Running=~obj.Running;
                            obj.Tutorial.Guide.performed("pause-toggled");
                        end
                        obj.releaseKeys();
                    case "stage"
                        if ismember(obj.Screen,["assembly","launchpad"])
                            obj.action('launch'); return;
                        end
                        sequence=msp.StagingSequence.describe(obj.Model.snapshot());
                        if ~sequence.CanAdvance || obj.Screen=="debrief"
                            obj.showNotice(sequence.Reason); return;
                        end
                        switch sequence.NextAction
                            case "ignite1", obj.action('launch'); return;
                            case {"separate1","separate2"}, obj.Model.separateStage();
                            case "ignite2", obj.Model.igniteEngine();
                            case "chute", obj.Model.deployChute();
                            case "cutchute", obj.Model.cutChute();
                            case "fairing", obj.Model.jettisonFairing();
                        end
                    case "ignite"
                        if obj.Screen=="flight", obj.Model.igniteEngine(); end
                    case "chute"
                        if ~brief.Allowed.Chute || obj.Screen~="flight"
                            obj.showNotice(brief.Reasons.Chute); return;
                        end
                        obj.Model.deployChute();
                    case "fairing"
                        if obj.Screen=="flight", obj.Model.jettisonFairing(); end
                    case "rcs"
                        if obj.Screen~="flight" || brief.IsTerminal, return; end
                        obj.Model.toggleRCS();
                    case "plan-open"
                        obj.PlannerPanel.select();
                        obj.App.ViewDropDown.Value='orbit';
                    case {"plan-draft","plan-delay"}
                        obj.Maneuver.markDraft();
                    case "plan-select"
                        obj.Maneuver.select(obj.PlannerPanel.values().SelectedIndex);
                        obj.syncManeuverFields(); obj.NodeExpanded=true;
                        obj.Renderer.setManeuverExpanded(true);
                    case "plan-delete"
                        obj.cancelMapPointer(); obj.Maneuver.remove(obj.Model.snapshot());
                        if ~isempty(obj.Maneuver.Plan), obj.syncManeuverFields(); end
                    case "plan-next"
                        obj.Maneuver.advance(obj.Model.snapshot());
                        obj.syncManeuverFields(); obj.SASMode='hold';
                    case "plan-build"
                        vm=obj.Maneuver.describeSelected(obj.Model.snapshot());
                        if ~vm.Available, obj.showNotice(vm.Reason); return; end
                        obj.Running=false; obj.releaseKeys();
                        draft=obj.PlannerPanel.values();
                        obj.Maneuver.build(obj.Model.snapshot(),draft.Delay,draft.Components);
                        obj.NodeExpanded=true;
                        obj.Renderer.setManeuverQueue(obj.Maneuver.Plans,obj.Maneuver.SelectedIndex, ...
                            obj.predictionPlan(obj.Model.snapshot()));
                        obj.Renderer.setManeuverExpanded(true);
                        obj.App.ViewDropDown.Value='orbit';
                    case "plan-align"
                        vm=obj.Maneuver.describe(obj.Model.snapshot());
                        if ~vm.CanAlign, obj.showNotice(vm.Status+" "+vm.Warning); return; end
                        obj.SASMode='maneuver';
                        obj.Notice="已选择机动方向；按 P 继续姿态控制，油门由你操纵。";
                    case "plan-clear"
                        obj.cancelMapPointer(); obj.hideMapAction();
                        obj.Maneuver.clear(); obj.Renderer.setManeuver([]);
                        if strcmp(obj.SASMode,'maneuver'), obj.SASMode='hold'; end
                    case "reset"
                        obj.loadScenario('pad');
                        obj.Screen="launchpad";
                    case "hangar"
                        if obj.Screen=="flight"
                            obj.showNotice('飞行中不能修改设计。需要重试时请选择「重新发射」。'); return;
                        end
                        obj.loadScenario('pad');
                    case "orbit"
                        if ~ismember(obj.Screen,["assembly","debrief"])
                            obj.showNotice('请返回装配间后选择训练。'); return;
                        end
                        obj.loadScenario('orbit');
                    case "return"
                        if ~ismember(obj.Screen,["assembly","debrief"])
                            obj.showNotice('请返回装配间后选择训练。'); return;
                        end
                        obj.loadScenario('return');
                    case "applycraft"
                        if obj.Screen~="assembly" || ~brief.Allowed.Configure
                            obj.showNotice('火箭配置只能在装配间应用。'); return;
                        end
                        c=obj.Model.Craft;
                        c.PayloadMass=obj.App.PayloadField.Value;
                        c.Fuel1=obj.App.Fuel1Field.Value;
                        c.Fuel2=obj.App.Fuel2Field.Value;
                        obj.Model.configure(c); obj.Running=false;
                        obj.clearFlight(); obj.syncConfiguration();
                    case "applyworld"
                        return; % Serialized legacy control is hidden and inert.
                    case "save"
                        obj.saveFlight();
                    case "load"
                        if ~ismember(obj.Screen,["assembly","debrief"])
                            obj.showNotice('请在装配间或结算后读取飞行存档。'); return;
                        end
                        obj.loadFlight();
                    case "left"
                        obj.Renderer.orbitCamera(-12,0); drawnow limitrate nocallbacks; return;
                    case "right"
                        obj.Renderer.orbitCamera(12,0); drawnow limitrate nocallbacks; return;
                    case "up"
                        obj.Renderer.orbitCamera(0,8); drawnow limitrate nocallbacks; return;
                    case "down"
                        obj.Renderer.orbitCamera(0,-8); drawnow limitrate nocallbacks; return;
                    case "near"
                        obj.Renderer.zoom(.85); drawnow limitrate nocallbacks; return;
                    case "far"
                        obj.Renderer.zoom(1.18); drawnow limitrate nocallbacks; return;
                    case "help"
                        obj.Running=false; obj.Keys=strings(0,1); obj.refresh();
                        uialert(obj.App.UIFigure,sprintf(['操作：W/S 俯仰，A/D 偏航，Q/E 滚转。\n' ...
                            'Shift 加油门，Control 减油门，Z 满油门，X 关闭油门。\n' ...
                            'Space 执行分级队列下一步，C 开伞，P 暂停，M 地图，N 机动规划。\n' ...
                            '分级队列含独立二级点火；最后一步会永久切断降落伞。\n' ...
                            'R 开关 RCS；J 抛整流罩，抛罩后不能复原。\n' ...
                            '手动转向时请先将姿态辅助切为「手动」。\n\n' ...
                            '反作用轮力矩有限；主发动机矢量需要推力，不能提供滚转力矩。\n' ...
                            '装配检查 → 前往发射台 → 点火 → 入轨 → 返回与结算。\n' ...
                            '「自动入轨」会控制姿态、油门及一级分离。\n' ...
                            '机动计算会暂停；对准节点后自行继续、点火与关机。\n' ...
                            '「转移」可搜索出发窗口、预测目标交会，并建立出发或捕获节点。\n' ...
                            '「轨道练习」「返回练习」可直接练习脱轨和回收。\n' ...
                            '大气内/推力期间最多 5×；100 m 以下下降限制 1×。\n' ...
                            '当前采用简化气动力与气动力矩，无再入热模型。']), ...
                            'MSP 飞行手册','Icon','info');
                end
                obj.Tutorial.Guide.performed(name);
                obj.Clock=tic; obj.Dirty=true; obj.refresh();
            catch ex
                uialert(obj.App.UIFigure,ex.message,'操作未完成','Icon','warning');
            end
        end

        function change(obj,source,value)
            if obj.Closed, return; end
            obj.UIBusy=obj.UIBusy+1;
            cleanup=onCleanup(@()obj.finishUIAction());
            if nargin>1 && isequal(source,obj.App.ThrottleSlider)
                if nargin<3, value=obj.App.ThrottleSlider.Value; end
                if ~isempty(obj.Autopilot) && obj.Autopilot.Active
                    obj.stopAutomatic("已手动接管。");
                end
                obj.App.ThrottleSlider.Value=value;
            end
            if nargin>1 && ~isempty(obj.Tutorial)
                if isequal(source,obj.App.PayloadField)
                    obj.Tutorial.Guide.performed("payload-edited");
                elseif isequal(source,obj.App.ViewDropDown) && strcmp(source.Value,'orbit')
                    obj.Tutorial.Guide.performed("map-opened");
                end
            end
            obj.Keys=strings(0,1);
            if strcmp(obj.SASMode,'maneuver')
                vm=obj.Maneuver.describe(obj.Model.snapshot());
                if ~vm.CanAlign
                    obj.SASMode='hold';
                    obj.Notice="先建立有效的机动节点，再选择机动方向。";
                end
            end
            obj.Dirty=true;
            obj.refresh();
        end

        function sidebarChanged(obj)
            if obj.Closed, return; end
            obj.Dirty=true; obj.HUDClock=[];
            obj.updateWorkshopRack();
            obj.Tutorial.refresh();
        end

        function toggleCamera(obj)
            if obj.Closed, return; end
            button=obj.App.CameraToggleButton;
            obj.CameraMinimized=~obj.CameraMinimized;
            if obj.CameraMinimized
                obj.CameraBar.Layout.Row=4;
                button.Text='+'; button.Tooltip='展开飞行镜头';
            else
                obj.CameraBar.Layout.Row=2;
                button.Text='−'; button.Tooltip='最小化飞行镜头';
            end
            obj.refresh(true);
            obj.Tutorial.Guide.performed("camera-toggled");
        end

        function performMapAction(obj)
            if obj.Closed, return; end
            command=obj.MapAction; epoch=obj.MapActionEpoch;
            obj.hideMapAction(); obj.cancelMapPointer();
            if command=="delete", obj.action('plan-delete'); return; end
            if ~ismember(command,["add","move"]), return; end
            try
                if epoch<=obj.Model.State.t || epoch>obj.Model.State.t+msp.ManeuverPlanner.MaximumDelay
                    obj.showNotice('请选择未来六小时内的轨道位置。'); return;
                end
                obj.Running=false; obj.releaseKeys(); obj.Clock=tic;
                if command=="move" && ~isempty(obj.Maneuver.Plan)
                    obj.Maneuver.retime(obj.Model.snapshot(),epoch);
                else
                    obj.Maneuver.append(obj.Model.snapshot(),epoch,[0;0;0]);
                end
                obj.NodeExpanded=false;
                obj.Renderer.setManeuverQueue(obj.Maneuver.Plans,obj.Maneuver.SelectedIndex, ...
                            obj.predictionPlan(obj.Model.snapshot()));
                obj.Renderer.setManeuverExpanded(false);
                obj.syncManeuverFields(); obj.PlannerPanel.select();
                obj.Notice="节点已就绪；点击展开手柄，沿轨道拖动调整时刻。";
            catch ex
                obj.Notice=string(ex.message);
            end
            obj.Dirty=true; obj.refresh();
        end

        function showTutorial(obj)
            if ~obj.Closed, obj.Tutorial.show(); end
        end

        function guideAction(obj,action)
            if ~obj.Closed, obj.Tutorial.Guide.performed(action); end
        end

        function focusLost(obj)
            if ~obj.Closed, obj.releaseKeys(true); end
        end

        function cameraChanged(obj)
            if obj.Closed, return; end
            obj.cancelMapPointer(); obj.hideMapAction();
            obj.releaseKeys();
            obj.NodeDragging=false; obj.Dragging=false; obj.Renderer.endManeuverDrag();
            if strcmp(obj.App.ViewDropDown.Value,'orbit')
                focus=string(obj.App.CameraDropDown.Value);
                obj.Renderer.setMapFocus(focus);
                if focus=="maneuver" && obj.Renderer.MapFocus~="maneuver"
                    obj.Notice="先创建机动节点，再聚焦到节点。";
                else
                    obj.Notice="";
                    if obj.Renderer.MapFocus==focus, obj.Tutorial.Guide.performed("map-focus"); end
                end
            else
                obj.FlightCameraMode=string(obj.App.CameraDropDown.Value);
            end
            obj.Dirty=true; obj.refresh();
        end

        function focusWorld(obj,focus)
            if obj.Closed, return; end
            obj.cancelMapPointer(); obj.hideMapAction();
            obj.releaseKeys(); obj.Dragging=false; obj.NodeDragging=false;
            obj.App.ViewDropDown.Value='orbit';
            obj.Renderer.setMapFocus(focus);
            obj.Dirty=true; obj.refresh();
        end

        function key(obj,event,isDown)
            if obj.Closed, return; end
            obj.UIBusy=obj.UIBusy+1;
            cleanup=onCleanup(@()obj.finishUIAction());
            focus=obj.App.UIFigure.CurrentObject;
            if isDown && (isa(focus,'matlab.ui.control.NumericEditField') || ...
                    isa(focus,'matlab.ui.control.EditField') || isa(focus,'matlab.ui.control.TextArea'))
                obj.ThrottleKeys=strings(0,1);
                return;
            end
            k=string(event.Key);
            if ismember(k,["shift","control"])
                % Account for time held through a slow draw, including a
                % release delivered before the next native timer callback.
                obj.adjustThrottle();
                obj.ThrottleClock=tic;
            end
            if isDown && ~isempty(obj.Autopilot) && obj.Autopilot.Active && ...
                    ismember(k,["w","s","a","d","q","e","shift","control","z","x","space","c","r","j"])
                obj.stopAutomatic("已手动接管。");
                if ismember(k,["w","s","a","d","q","e"]), obj.SASMode='manual'; end
            end
            if isDown
                first=~ismember(k,obj.LatchedActions);
                obj.LatchedActions=unique([obj.LatchedActions;k]);
                obj.Keys=unique([obj.Keys;k]); obj.KeyClock=tic;
                if ismember(k,["shift","control"]) && obj.Screen~="debrief"
                    obj.ThrottleKeys=unique([obj.ThrottleKeys;k]);
                end
                if first
                    switch k
                        case 'f5', obj.action('quicksave');
                        case 'f9', obj.action('quickload');
                        case 'space', obj.action('stage');
                        case 'c', obj.action('chute');
                        case 'r', obj.action('rcs');
                        case 'j', obj.action('fairing');
                        case 'n', obj.action('plan-open');
                        case 'p', obj.action('pause');
                        case 'return', obj.action('launch');
                        case 'z'
                            obj.ThrottleKeys=strings(0,1);
                            if obj.Screen~="debrief"
                                obj.App.ThrottleSlider.Value=100;
                                if strcmp(obj.SASMode,'ascent'), obj.SASMode='hold'; end
                                obj.Dirty=true;
                            end
                        case 'x'
                            obj.ThrottleKeys=strings(0,1);
                            if obj.Screen~="debrief"
                                obj.App.ThrottleSlider.Value=0;
                                if strcmp(obj.SASMode,'ascent')
                                    obj.SASMode='hold';
                                end
                                obj.Dirty=true;
                            end
                        case 'm'
                            if strcmp(obj.App.ViewDropDown.Value,'flight')
                                obj.App.ViewDropDown.Value='orbit';
                                obj.Tutorial.Guide.performed("map-opened");
                            else
                                obj.App.ViewDropDown.Value='flight';
                            end
                            obj.Dirty=true;
                        case 'leftarrow', obj.action('left');
                        case 'rightarrow', obj.action('right');
                        case 'uparrow', obj.action('up');
                        case 'downarrow', obj.action('down');
                    end
                end
            else
                obj.Keys(obj.Keys==k)=[];
                obj.ThrottleKeys(obj.ThrottleKeys==k)=[];
                obj.LatchedActions(obj.LatchedActions==k)=[];
            end
        end

        function scroll(obj,event)
            if obj.NodeDragging || obj.EpochDragging, return; end
            hit=hittest(obj.App.UIFigure);
            if obj.isCameraControl(hit), return; end
            step=1.12;
            if strcmp(obj.App.ViewDropDown.Value,'orbit'), step=1.26; end
            obj.Renderer.zoom(step^event.VerticalScrollCount);
            drawnow limitrate nocallbacks;
        end

        function mouseDown(obj,h,point,selection)
            % Optional event values exercise the same state machine in UI tests.
            if obj.Closed, return; end
            if ~obj.ensureQueue(), return; end
            if nargin<2, h=obj.App.UIFigure.CurrentObject; end
            if nargin<3, point=obj.App.UIFigure.CurrentPoint; end
            if nargin<4, selection=string(obj.App.UIFigure.SelectionType); end
            if isequal(h,obj.MapActionButton) || obj.isCameraControl(h), return; end
            obj.cancelMapPointer(); obj.hideMapAction();
            onMap=strcmp(obj.App.ViewDropDown.Value,'orbit');
            if obj.Screen=="assembly" && ~onMap && isequal(obj.App.SideTabs.SelectedTab,obj.App.MissionTab) && isequal(obj.WorkshopPages.SelectedTab,obj.WorkshopPanel) && string(selection)=="normal"
                item=h;
                while ~isempty(item) && isgraphics(item)
                    if isappdata(item,'RackPart')
                        obj.DragPart=getappdata(item,'RackPart'); return;
                    end
                    if isappdata(item,'AxialIndex')
                        select=getappdata(obj.WorkshopPanel,'SelectPart');
                        obj.BranchIndex=getappdata(item,'AxialIndex'); obj.PressPoint=point;
                        select(obj.BranchIndex); return;
                    end
                    item=item.Parent;
                end
            end
            hitCraft=onMap && obj.Renderer.isSpacecraft(h,point);
            if onMap && string(selection)=="open"
                bodyId=obj.Renderer.bodyIdForObject(h);
                if strlength(bodyId)>0
                    obj.focusWorld("body:"+bodyId); return;
                elseif hitCraft
                    obj.focusWorld('craft'); return;
                elseif obj.Renderer.isManeuverNode(h,point)
                    selection="normal";
                else
                    return;
                end
            end
            if string(selection)~="normal", return; end
            hitBody=onMap && strlength(obj.Renderer.bodyIdForObject(h))>0;
            obj.PressPoint=point; obj.MousePoint=point; obj.MouseClock=tic;
            if hitCraft
                obj.PointerKind="craft"; return;
            end
            if onMap && ~obj.Autopilot.Active && ~isempty(obj.Maneuver.Plan)
                if obj.Renderer.isManeuverNode(h,point)
                    index=obj.Renderer.maneuverIndexForObject(h);
                    if index>0 && index~=obj.Maneuver.SelectedIndex
                        obj.Maneuver.select(index); obj.syncManeuverFields();
                        obj.NodeExpanded=false; obj.Dirty=true;
                        obj.Renderer.setManeuverQueue(obj.Maneuver.Plans,index, ...
                            obj.predictionPlan(obj.Model.snapshot()));
                        obj.Renderer.setManeuverExpanded(false);
                    end
                    obj.PointerKind="node"; return;
                end
                guide=obj.Maneuver.describeSelected(obj.Model.snapshot());
                if guide.Available && obj.Renderer.beginManeuverDrag(h,point)
                    if obj.Maneuver.Plan.Epoch<obj.Model.State.t-1e-8
                        obj.Renderer.endManeuverDrag();
                        obj.showNotice('节点时刻已过，请重新计算未来节点后再拖动。'); return;
                    end
                    if obj.Maneuver.SelectedIndex==obj.Maneuver.ExecutionIndex && ...
                            norm(obj.Model.State.engineDeltaV-obj.Maneuver.Baseline)>1e-8
                        obj.Running=false; obj.releaseKeys();
                        try
                            obj.Maneuver.rebaseRemaining(obj.Model.snapshot());
                            obj.Renderer.setManeuverQueue(obj.Maneuver.Plans,obj.Maneuver.SelectedIndex, ...
                            obj.predictionPlan(obj.Model.snapshot()));
                            obj.Renderer.endManeuverDrag();
                            obj.Renderer.beginManeuverDrag(h,point);
                            obj.syncManeuverFields();
                        catch ex
                            obj.Renderer.endManeuverDrag();
                            obj.showNotice(ex.message); return;
                        end
                    end
                    obj.NodeDragging=true; obj.NodeExpanded=true;
                    obj.Renderer.setManeuverExpanded(true);
                    obj.NodeDragEpoch=obj.Maneuver.Plan.Epoch;
                    obj.Running=false; obj.releaseKeys(); obj.Clock=tic;
                    obj.Notice="拖动手柄调整剩余机动 Δv；飞行已暂停。";
                    obj.Dirty=true; return;
                end
            end
            originalHit=h;
            while ~isempty(h) && isgraphics(h)
                if isequal(h,obj.App.SceneAxes) || ...
                        (isprop(h,'Tag') && strcmp(h.Tag,'msp-scene-background'))
                    obj.PointerKind="scene";
                    if onMap && ~hitBody && ~obj.Autopilot.Active
                        [epoch,hit]=obj.Renderer.pickRoute(point,originalHit);
                        if hit, obj.ClickEpoch=epoch; end
                    end
                    break;
                end
                h=h.Parent;
            end
        end

        function mouseMove(obj,point)
            if obj.Closed, return; end
            supplied=nargin>1;
            if ~supplied, point=obj.App.UIFigure.CurrentPoint; end
            if obj.BranchIndex>0
                delta=point(:)-obj.PressPoint(:);
                if norm(delta)>5
                    obj.Renderer.moveBranch(obj.BranchIndex,delta);
                    obj.Renderer.snapInterface(point,obj.BranchIndex);
                    if isempty(obj.HeldSequence)
                        prefix=getappdata(obj.WorkshopPanel,'PrefixSequence');
                        obj.HeldSequence=prefix(obj.BranchIndex);
                        obj.StagingPanel.update(obj.HeldSequence);
                    end
                end
                return;
            end
            if obj.DragPart~=""
                obj.Renderer.snapInterface(point); return;
            end
            if obj.NodeDragging || obj.EpochDragging
                if ~supplied && toc(obj.MouseClock)<.016, return; end
                viewportSize=obj.App.UIFigure.Position(3:4);
                if any(point<0) || any(point>viewportSize)
                    obj.commitManeuverDrag(); obj.cancelMapPointer(); obj.Dirty=true; return;
                end
                obj.MouseClock=tic;
                if obj.EpochDragging, obj.applyEpochDrag(point);
                else, obj.applyManeuverDrag(point); end
                return;
            end
            if obj.PointerKind=="" || (~supplied && toc(obj.MouseClock)<.03), return; end
            if ~obj.Dragging && norm(point-obj.PressPoint)<5, return; end
            obj.MouseClock=tic;
            if obj.PointerKind=="node"
                if obj.Renderer.beginOrbitNodeDrag()
                    obj.EpochDragging=true; obj.Running=false; obj.releaseKeys();
                    obj.NodeExpanded=true; obj.Renderer.setManeuverExpanded(true);
                    obj.Clock=tic; obj.applyEpochDrag(point);
                end
                return;
            end
            obj.Dragging=true; obj.ClickEpoch=NaN;
            delta=point-obj.MousePoint; obj.MousePoint=point;
            obj.Renderer.dragCamera(delta(1),delta(2)); drawnow limitrate nocallbacks;
        end

        function mouseUp(obj,point)
            if obj.Closed, return; end
            if nargin<2, point=obj.App.UIFigure.CurrentPoint; end
            if obj.BranchIndex>0
                index=obj.BranchIndex; distance=norm(point(:)-obj.PressPoint(:));
                obj.cancelMapPointer();
                if distance>8 && obj.Screen=="assembly" && isequal(obj.App.SideTabs.SelectedTab,obj.App.MissionTab) && isequal(obj.WorkshopPages.SelectedTab,obj.WorkshopPanel)
                    rack=getappdata(obj.WorkshopPanel,'PartsRack');
                    bounds=getpixelposition(rack,true); pt=point(:)';
                    inRack=all(pt>=bounds(1:2)) && all(pt<=bounds(1:2)+bounds(3:4));
                    if inRack
                        remove=getappdata(obj.WorkshopPanel,'RemoveBranch'); remove(index);
                    else
                        slot=obj.Renderer.snapInterface(point,index); obj.Renderer.snapInterface([]);
                        if slot>0
                            move=getappdata(obj.WorkshopPanel,'MoveBranch'); move(index,slot);
                        end
                    end
                end
                return;
            end
            if obj.DragPart~=""
                slot=obj.Renderer.snapInterface(point); id=obj.DragPart;
                obj.cancelMapPointer();
                if slot>0 && obj.Screen=="assembly" && isequal(obj.App.SideTabs.SelectedTab,obj.App.MissionTab) && isequal(obj.WorkshopPages.SelectedTab,obj.WorkshopPanel)
                    insert=getappdata(obj.WorkshopPanel,'InsertAt'); insert(slot,id);
                end
                return;
            end
            % A short drag may finish before a throttled motion callback.
            % Always consume its final position before deciding click/drag.
            if ~obj.NodeDragging && ~obj.EpochDragging && obj.PointerKind~="" && ...
                    norm(point-obj.PressPoint)>=5
                obj.mouseMove(point);
            end
            if obj.NodeDragging
                obj.applyManeuverDrag(point);
                obj.commitManeuverDrag();
            elseif obj.EpochDragging
                obj.applyEpochDrag(point);
                obj.commitManeuverDrag();
            elseif ~obj.Dragging && norm(point-obj.PressPoint)<5
                if obj.PointerKind=="node" && ~isempty(obj.Maneuver.Plan)
                    if obj.NodeExpanded
                        obj.showMapAction("delete",point,NaN);
                    else
                        obj.NodeExpanded=true; obj.Renderer.setManeuverExpanded(true);
                        obj.Notice="拖动六向手柄调整 Δv；拖动节点调整点火时刻。";
                    end
                elseif obj.PointerKind=="scene" && isfinite(obj.ClickEpoch)
                    vm=obj.Maneuver.describe(obj.Model.snapshot());
                    if vm.Available
                        obj.showMapAction("add",point,obj.ClickEpoch);
                    else
                        obj.Notice=vm.Reason;
                    end
                elseif obj.PointerKind=="scene"
                    obj.NodeExpanded=false; obj.Renderer.setManeuverExpanded(false);
                end
            end
            obj.cancelMapPointer(); obj.Dirty=true;
        end

        function loadScenario(obj,name)
            obj.UIBusy=obj.UIBusy+1;
            cleanup=onCleanup(@()obj.finishUIAction());
            obj.Model.loadScenario(name);
            obj.Running=false;
            obj.clearFlight();
            obj.Screen="flight";
            if strcmp(name,'orbit')
                obj.App.ViewDropDown.Value='orbit'; obj.SASMode='retrograde';
            elseif strcmp(name,'return')
                obj.App.ViewDropDown.Value='flight'; obj.SASMode='hold';
            else
                obj.Screen="assembly";
            end
            obj.App.SideTabs.SelectedTab=obj.App.CraftTab;
            obj.syncConfiguration(); obj.Dirty=true;
        end

        function refresh(obj,forceUI,s)
            if nargin<2, forceUI=true; end
            if nargin<3, s=[]; end
            if obj.Closed || obj.Refreshing || ~obj.ensureQueue(), return; end
            obj.Refreshing=true;
            cleanup=onCleanup(@()obj.finishRefresh());
            obj.ensureMissionSystem();
            % A captured pointer owns the lightweight draft until release.
            if obj.NodeDragging || obj.EpochDragging
                obj.Renderer.refreshDraft();
                drawnow limitrate nocallbacks; return;
            end
            a=obj.App;
            if isempty(s), s=obj.Model.snapshot(); end
            t=s.Telemetry;
            if obj.Screen~="assembly", obj.Renderer.setAssemblyDraft([],0); end
            forecasts=obj.predictionPlan(s);
            [plans,index,displayForecasts,editable]=obj.displayManeuvers(s,forecasts);
            obj.Renderer.setManeuverEditable(editable);
            obj.Renderer.setManeuverQueue(plans,index,displayForecasts);
            obj.syncCameraControl();
            obj.updateCameraPanel(s,forceUI);
            obj.Renderer.update(s,string(a.ViewDropDown.Value),obj.FlightCameraMode);
            if ~forceUI && obj.Running && ~isempty(obj.HUDClock) && toc(obj.HUDClock)<.15
                drawnow limitrate; return;
            end
            if forceUI || ~obj.Running, obj.Missions.update(s); end
            guidance=obj.Maneuver.describe(s);
            brief=msp.FlightDirector.describe(s);
            if brief.IsTerminal
                obj.Screen="debrief"; obj.Running=false; obj.Keys=strings(0,1);
            end
            selectedTab=a.SideTabs.SelectedTab;
            transferVisible=isequal(selectedTab,obj.TransferPanel.Tab);
            if forceUI || transferVisible || strcmp(a.ViewDropDown.Value,'orbit')
                transfer=obj.Transfer.describe(s,obj.TransferPanel.values(),forecasts);
                if forceUI || transferVisible
                    transfer.Busy=obj.TransferBusy;
                    transfer.HasNode=~isempty(obj.Maneuver.Plan);
                    obj.TransferPanel.update(transfer);
                end
                if transfer.Stale, obj.Renderer.setEncounter([]); end
            end
            direction=guidance.TargetDirection;
            if obj.Autopilot.Active && isfield(obj.AutoOutput,'Controls') && ...
                    isfield(obj.AutoOutput.Controls,'targetDirection')
                direction=obj.AutoOutput.Controls.targetDirection;
            end
            obj.Instruments.update(s,direction); obj.Propulsion.update(s);
            if forceUI || isequal(selectedTab,obj.PlannerPanel.Tab)
                obj.PlannerPanel.setQueue(obj.Maneuver.queueView(s));
                obj.PlannerPanel.updateEditor(obj.Maneuver.describeSelected(s),guidance.CanAlign);
            end
            if forceUI || ~obj.LandingMode
                execution=guidance;
                if obj.Autopilot.Active
                    execution=obj.Autopilot.executionForecast(s,guidance);
                end
                obj.PlannerPanel.updateForecast(execution);
                obj.updateOrbitInstruments(execution);
            end
            obj.updateSASButtons(guidance.CanAlign);
            a.ClockLabel.Text=sprintf('T+ %02d:%02d:%05.2f',floor(s.State.t/3600),mod(floor(s.State.t/60),60),mod(s.State.t,60));
            obj.TelemetryPanel.update(s);
            if s.State.phase=="pad" || s.State.phase=="landed"
                a.OrbitLabel.Text=sprintf('远地点  —\n近地点  —');
            else
                a.OrbitLabel.Text=sprintf('远地点  %s\n近地点  %s',obj.heightText(t.apoapsis),obj.heightText(t.periapsis));
            end
            a.StageLabel.Text=sprintf('当前级  %d / 3     推重比  %.2f',s.State.stage,t.twr);
            if isfield(s.World,'System')
                worldLabel=sprintf('%s · %d 天体',s.World.System.Name,numel(s.World.System.Bodies));
                if msp.GravityModel.isNBody(s.World), worldLabel=worldLabel+" · 多体引力"; end
            else
                worldLabel=sprintf('%s · R %.0f km',s.World.Name,s.World.Radius/1000);
            end
            if isfield(s,'Reference'), worldLabel=worldLabel+" · 参考 "+s.Reference.Name; end
            if string(a.WorldLabel.Text)~=worldLabel, a.WorldLabel.Text=worldLabel; end
            if obj.Running, a.PauseButton.Text='暂停  P'; else, a.PauseButton.Text='继续  P'; end
            obj.updateMissionUI(brief,s);
            sequence=msp.StagingSequence.describe(s);
            if obj.Screen=="assembly" && ~isempty(obj.HeldSequence)
                sequence=obj.HeldSequence;
            elseif obj.Screen=="assembly" && obj.WorkshopDirty
                draft=getappdata(obj.WorkshopPanel,'DraftSequence');
                if ~isempty(draft), sequence=draft; end
            end
            obj.StagingPanel.update(sequence);
            a.StageButton.Text=sequence.NextLabel+"  Space";
            a.StageButton.Enable=matlab.lang.OnOffSwitchState(sequence.CanAdvance && obj.Screen~="debrief");
            a.StageButton.Tooltip=sequence.Reason;
            if obj.Screen=="assembly"
                a.StageButton.Text='发射台  Space';
                available=matlab.lang.OnOffSwitchState(brief.Allowed.Launch && ~obj.hasPendingConfiguration());
                a.StageButton.Enable=available;
                hint="航天器将移至发射台，发动机保持关闭。";
                if ~available, hint="请先应用「火箭」页的参数修改。"; end
                obj.StagingPanel.launchAction('前往发射台',available,hint);
                a.StageButton.Tooltip=hint;
            elseif obj.Screen=="launchpad"
                obj.StagingPanel.launchAction('发射',true,brief.Preflight.Checks(1));
                a.StageButton.Enable='on'; a.StageButton.Text='发射  Space';
                a.StageButton.Tooltip=brief.Preflight.Checks(1);
            end
            if ~obj.Autopilot.Active
                message=string(s.State.message);
                if obj.Notice~="", message=obj.Notice; end
                a.StatusLabel.Text=message+"  |  "+obj.runStatus();
            end
            if string(s.State.message)~=obj.LastMessage
                obj.Log=[obj.Log;sprintf('T+ %.1fs  %s',s.State.t,s.State.message)];
                obj.Log=obj.Log(max(1,end-24):end);
                a.EventsArea.Value=cellstr(obj.Log);
                obj.LastMessage=string(s.State.message);
            end
            a.ThrottleLabel.Text=sprintf('指令油门  %.0f%%',a.ThrottleSlider.Value);
            obj.updateTaskUI(s,brief,forceUI);
            if ~isempty(obj.Tutorial), obj.Tutorial.refresh(); end
            obj.LastPhase=s.State.phase;
            drawnow limitrate;
            obj.HUDClock=tic;
        end

        function data=checkpoint(obj)
            obj.ensureMissionSystem();
            ui=struct('SASMode',string(obj.SASMode),'LandingMode',obj.LandingMode, ...
                'View',string(obj.App.ViewDropDown.Value),'Camera',obj.FlightCameraMode, ...
                'Throttle',obj.App.ThrottleSlider.Value,'Screen',obj.Screen);
            if obj.Autopilot.Active, ui.SASMode="hold"; ui.Throttle=0; end
            data=msp.FlightCheckpoint.capture(obj.Model,obj.Maneuver,obj.Missions,ui);
        end

        function restoreCheckpoint(obj,data)
            obj.UIBusy=obj.UIBusy+1;
            cleanup=onCleanup(@()obj.finishUIAction());
            [model,queue,missions,ui]=msp.FlightCheckpoint.restore(data);
            ui=obj.validateCheckpointUI(ui);
            obj.stopAutomatic("已读取存档，交还手动驾驶。");
            obj.Autopilot.clearLog();
            obj.Running=false; obj.cancelMapPointer(); obj.hideMapAction(); obj.releaseKeys(true);
            obj.Model=model; obj.Maneuver=queue; obj.Missions=missions;
            delete(obj.MissionPanel);
            obj.MissionPanel=obj.makeMissionPanel(missions.Pack,model.World,@(name)obj.action(name));
            obj.TelemetryPanel.reset(); obj.Transfer.reset(); obj.Renderer.reset(); obj.resetFlightCamera(); obj.syncConfiguration();
            obj.Screen="flight";
            if model.State.phase=="pad", obj.Screen="launchpad"; end
            obj.SASMode='hold'; obj.App.ThrottleSlider.Value=0; obj.App.WarpDropDown.Value='1';
            obj.setLandingMode(isfield(ui,'LandingMode') && isequal(ui.LandingMode,true));
            if isfield(ui,'SASMode') && ismember(string(ui.SASMode),["hold","manual","prograde","retrograde", ...
                    "normal","antinormal","radial","antiradial","ascent","maneuver","surface-retrograde"])
                obj.SASMode=char(ui.SASMode);
            end
            if strcmp(obj.SASMode,'surface-retrograde') && ~obj.LandingMode, obj.SASMode='hold'; end
            if strcmp(obj.SASMode,'maneuver') && isempty(queue.ExecutionPlan), obj.SASMode='hold'; end
            if isfield(ui,'Throttle') && isnumeric(ui.Throttle) && isscalar(ui.Throttle) && ...
                    isfinite(ui.Throttle) && ui.Throttle>=0 && ui.Throttle<=100
                obj.App.ThrottleSlider.Value=ui.Throttle;
            end
            if isfield(ui,'View') && ismember(string(ui.View),["flight","orbit"])
                obj.App.ViewDropDown.Value=char(ui.View);
            end
            if isfield(ui,'Camera') && ismember(string(ui.Camera),["chase","orbit"])
                obj.FlightCameraMode=string(ui.Camera);
            end
            obj.App.SideTabs.SelectedTab=obj.MissionPanel.Tab;
            obj.syncManeuverFields(); obj.LastError=""; obj.Log="飞行存档已恢复。"; obj.LastMessage="";
            obj.WarpTarget=NaN; obj.Clock=tic; obj.Dirty=true; obj.refresh();
        end

        function missionPlanReady(obj,result,failure,cancelled)
            if obj.Closed || ~obj.AutoPlanning, return; end
            % A timer can run while MATLAB dispatches a background result.
            % Keep the pending request locked until the pilot consumes it.
            obj.UIBusy=obj.UIBusy+1;
            cleanup=onCleanup(@()obj.finishUIAction());
            if cancelled || ~isempty(failure)
                reason="自动机动计算已取消。";
                if ~isempty(failure), reason="自动机动计算未完成："+string(failure.message); end
                obj.stopAutomatic(reason); obj.Running=false;
            elseif obj.Autopilot.Active
                accepted=obj.Autopilot.acceptPlan(obj.Model.snapshot(),result);
                if ~accepted
                    obj.stopAutomatic("飞行状态已改变，请重新启用自动执行。"); obj.Running=false;
                else
                    obj.AutoOutput=obj.Autopilot.describe();
                    if ~obj.Autopilot.Active, obj.Running=false; end
                end
            end
            obj.AutoPlanning=false;
            obj.Clock=tic; obj.Dirty=true; obj.refresh();
        end

        function mapForecastReady(obj,result,failure,cancelled)
            if obj.Closed, return; end
            if obj.Renderer.acceptForecast(result,failure,cancelled)
                obj.Dirty=true;
            end
            if ~isempty(failure)
                obj.Notice="轨道预览更新失败："+string(failure.message);
                obj.Dirty=true;
            end
        end

        function status=mapForecastStatus(obj)
            status=obj.Renderer.forecastStatus();
        end

        function shutdown(obj)
            if ~isempty(obj.WorkshopPanel) && isgraphics(obj.WorkshopPanel)
                setRackVisible=getappdata(obj.WorkshopPanel,'SetRackVisible');
                setRackVisible(false);
                obj.WorkshopPanel=[];
            end
            if obj.Closed, return; end
            obj.Closed=true; obj.Running=false;
            if ~isempty(obj.Tutorial), delete(obj.Tutorial); end
            if ~isempty(obj.CameraRenderer), delete(obj.CameraRenderer); end
            obj.stopAutomatic("会话已关闭。");
            if ismethod(obj.App,'cancelMapForecast'), obj.App.cancelMapForecast(); end
            if ~isempty(obj.Loop) && isvalid(obj.Loop)
                stop(obj.Loop); delete(obj.Loop);
            end
        end
        function delete(obj)
            obj.shutdown();
        end
    end
    methods (Access=private)
        function updateWorkshopRack(obj)
            if isempty(obj.WorkshopPanel) || ~isgraphics(obj.WorkshopPanel), return; end
            visible=obj.Screen=="assembly" && obj.WorkshopPages.Visible && ...
                isequal(obj.App.SideTabs.SelectedTab,obj.App.MissionTab) && ...
                isequal(obj.WorkshopPages.SelectedTab,obj.WorkshopPanel);
            setVisible=getappdata(obj.WorkshopPanel,'SetRackVisible');
            if ~isa(setVisible,'function_handle'), return; end
            setVisible(visible);
        end

        function hit=isCameraControl(obj,h)
            hit=~isempty(h) && (isequal(h,obj.CameraPanel) || isequal(h,obj.CameraBar) || ...
                isequal(h.Parent,obj.CameraBar) || isequal(ancestor(h,'uipanel'),obj.CameraPanel));
        end

        function resetFlightCamera(obj)
            % A new flight or restored world owns a fresh sky and camera frame.
            if ~isempty(obj.CameraRenderer)
                delete(obj.CameraRenderer); obj.CameraRenderer=[];
            end
            obj.CameraClock=[];
        end

        function updateCameraPanel(obj,snapshot,force)
            show=strcmp(obj.App.ViewDropDown.Value,'orbit') && ...
                ~ismember(snapshot.State.phase,["landed","crashed"]);
            obj.CameraBar.Visible=matlab.lang.OnOffSwitchState(show);
            if ~show || obj.CameraMinimized
                obj.CameraPanel.Visible='off'; obj.CameraClock=[]; return;
            end
            if ~force && ~isempty(obj.CameraClock) && toc(obj.CameraClock)<.15, return; end
            obj.CameraPanel.Visible='on';
            if isempty(obj.CameraRenderer)
                obj.CameraRenderer=msp.SceneRenderer.fromDesign( ...
                    obj.App.CameraAxes,obj.App.CameraBackgroundAxes,true);
            end
            obj.CameraRenderer.updateFlightCamera(snapshot,obj.FlightCameraMode);
            obj.CameraClock=tic;
        end

        function finishUIAction(obj)
            if isvalid(obj), obj.UIBusy=max(0,obj.UIBusy-1); end
        end

        function finishRefresh(obj)
            if isvalid(obj), obj.Refreshing=false; end
        end

        function panel=makeMissionPanel(obj,pack,world,callback)
            panel=msp.MissionPanel(obj.App.SideTabs,pack,world,callback,obj.App);
        end

        function ensureMissionSystem(obj)
            if isempty(obj.FlightDeck)
                if ~isempty(obj.LandingPanel) && isvalid(obj.LandingPanel)
                    delete(obj.LandingPanel); obj.LandingPanel=[];
                end
                obj.FlightDeck=msp.FlightDeckPanel(obj.App.ManeuverGuidePanel, ...
                    obj.App.ManeuverGuideGrid,@(name)obj.action(name),obj.App.OpenPlannerButton,obj.App);
                obj.FlightDeck.setMode(obj.LandingMode);
            end
            if ~obj.ForecastConnected && ismethod(obj.App,'startMapForecast')
                obj.Renderer.setForecastScheduler(@(snapshot,nodes,token) ...
                    obj.scheduleMapForecast(snapshot,nodes,token));
                obj.ForecastConnected=true;
            end
            if ~isempty(obj.Missions), return; end
            pack=msp.MissionDefinition.loadStartup(obj.Model.World);
            obj.Missions=msp.MissionTracker(pack);
            obj.Autopilot=msp.MissionAutopilot(); obj.AutoOutput=obj.Autopilot.describe();
            obj.MissionPanel=obj.makeMissionPanel(pack,obj.Model.World,@(name)obj.action(name));
            obj.GroundButton=obj.App.SASGroundButton;
            obj.CraftPreset=obj.App.CraftPresetDropDown;
            obj.QuickFile=string(fullfile(fileparts(fileparts(mfilename('fullpath'))),'saves','msp-quicksave.mat'));
            obj.setLandingMode(false);
        end

        function closeWorkshop(obj,craft)
            obj.UIBusy=obj.UIBusy+1;
            cleanup=onCleanup(@()obj.finishUIAction());
            if obj.Screen~="assembly", return; end
            if ~isempty(craft) && obj.Screen=="assembly"
                obj.Model.configure(craft); obj.clearFlight(); obj.syncConfiguration();
                obj.setLandingMode(isfield(craft,'Lander'));
            else
                obj.resetWorkshop(true);
            end
            obj.refresh();
        end

        function resetWorkshop(obj,select)
            if ~isempty(obj.WorkshopPanel) && isgraphics(obj.WorkshopPanel)
                setRackVisible=getappdata(obj.WorkshopPanel,'SetRackVisible');
                setRackVisible(false);
                obj.WorkshopPanel=[];
            end
            obj.WorkshopDirty=false; obj.Renderer.setAssemblyDraft([],0);
            obj.WorkshopPanel=msp.axialWorkshop(obj.WorkshopPages,obj.Model.Craft,obj.Model.World, ...
                @(craft)obj.closeWorkshop(craft),@(parts,index,dirty)obj.previewWorkshop(parts,index,dirty), ...
                obj.Renderer,@(event)obj.Tutorial.Guide.performed(event),obj.App);
            obj.WorkshopPages.SelectedTab=obj.WorkshopPanel;
            if select, obj.App.SideTabs.SelectedTab=obj.App.MissionTab; end
        end

        function previewWorkshop(obj,parts,index,dirty)
            obj.WorkshopDirty=dirty;
            if obj.Screen=="assembly"
                obj.Renderer.setAssemblyDraft(parts,index);
                if ~isempty(obj.WorkshopPanel) && isgraphics(obj.WorkshopPanel)
                    seq=getappdata(obj.WorkshopPanel,'DraftSequence');
                    if ~isempty(seq), obj.StagingPanel.update(seq); end
                end
                obj.Dirty=true;
            end
        end

        function setLandingMode(obj,enabled)
            obj.LandingMode=logical(enabled);
            obj.FlightDeck.setMode(enabled);
            obj.GroundButton.Visible=matlab.lang.OnOffSwitchState(enabled);
            if enabled
                obj.App.AutoAscentButton.Layout.Column=[1 2];
                obj.App.AutoAscentButton.Text='自动入轨';
            else
                obj.App.AutoAscentButton.Layout.Column=[1 3];
                obj.App.AutoAscentButton.Text='自动入轨（油门 / 分级）';
                if strcmp(obj.SASMode,'surface-retrograde'), obj.SASMode='hold'; end
            end
        end

        function startAutomatic(obj)
            if obj.WorkshopDirty
                obj.showNotice('请先前往发射台，使用当前装配执行任务。'); return;
            end
            if obj.hasPendingConfiguration()
                obj.showNotice('先应用航天器配置，再启用自动执行。'); return;
            end
            mission=obj.Missions.describe(obj.Model.snapshot());
            if mission.SelectedId=="" || mission.Completed || mission.Failed
                obj.showNotice('请先选择一个尚未完成的任务。'); return;
            end
            if mission.Strategy=="land_body" && ~isfield(obj.Model.Craft,'Lander')
                obj.showNotice('动力着陆任务需要着陆器。请在装配间选择「着陆器组合」。'); return;
            end
            if ~ismethod(obj.App,'startMissionPlan')
                obj.showNotice('请重新打开 MSP，以启用新版自动任务。'); return;
            end
            obj.AutoOutput=obj.Autopilot.start(obj.Model.snapshot(),mission);
            if ~obj.AutoOutput.Active
                obj.Running=false; obj.App.ThrottleSlider.Value=0;
                obj.showNotice(obj.AutoOutput.Status); return;
            end
            obj.cancelMapPointer(); obj.releaseKeys(true); obj.WarpTarget=NaN;
            obj.App.ThrottleSlider.Value=0; obj.SASMode='hold';
            obj.Screen="flight"; obj.Running=true; obj.Clock=tic;
            obj.App.SideTabs.SelectedTab=obj.MissionPanel.Tab;
            obj.Notice="自动任务开始；驾驶键或 X 可随时接管。";
        end

        function stopAutomatic(obj,reason)
            if nargin<2, reason="已手动接管。"; end
            wasActive=~isempty(obj.Autopilot) && obj.Autopilot.Active;
            obj.AutoPlanning=false;
            if wasActive
                obj.Autopilot.stop(reason); obj.AutoOutput=obj.Autopilot.describe();
                obj.App.ThrottleSlider.Value=0; obj.SASMode='hold'; obj.Notice=string(reason);
            end
            if ismethod(obj.App,'cancelMissionPlan') && isvalid(obj.App)
                obj.App.cancelMissionPlan();
            end
        end

        function advanceAutomaticFrame(obj,elapsed)
            % Large worlds can opt into several normal control cycles per
            % frame at the player's requested warp. Sample mission conditions
            % between cycles and yield promptly for pause/takeover.
            steps=1; world=obj.Model.World;
            fixedStep=isfield(world,'System') && isfield(world.System.Numerics,'AutomaticStepsPerFrame');
            if fixedStep
                steps=min(world.System.Numerics.AutomaticStepsPerFrame, ...
                    str2double(obj.App.WarpDropDown.Value));
            end
            started=tic;
            for k=1:steps
                obj.advanceAutomatic(elapsed,fixedStep);
                if ~obj.Running || obj.AutoPlanning || ~obj.Autopilot.Active || ...
                        obj.Model.State.phase~="flight" || toc(started)>.05 || k==steps
                    break
                end
                obj.Missions.update(obj.Model.snapshot());
            end
            if obj.Autopilot.Active
                command=100*obj.AutoOutput.Controls.throttle;
                if obj.App.ThrottleSlider.Value~=command, obj.App.ThrottleSlider.Value=command; end
            end
        end

        function advanceAutomatic(obj,elapsed,fixedStep)
            snapshot=obj.Model.snapshot();
            out=obj.Autopilot.update(snapshot,.1); obj.AutoOutput=out;
            if out.NeedsPlan
                obj.AutoPlanning=true; obj.AppliedWarp=0;
                try
                    obj.App.startMissionPlan(snapshot,out.Request);
                catch ex
                    obj.AutoPlanning=false; obj.stopAutomatic("自动机动计算未启动："+string(ex.message));
                    obj.Running=false;
                end
                return;
            end
            if ~out.Active
                obj.Running=false; obj.App.ThrottleSlider.Value=0;
                obj.SASMode='hold'; obj.Notice=out.Status; return;
            end
            for command=out.Actions(:)'
                switch command
                    case "launch", obj.Model.launch();
                    case "separate", obj.Model.separateStage();
                    case "ignite", obj.Model.igniteEngine();
                    case "chute", obj.Model.deployChute();
                    case "fairing", obj.Model.jettisonFairing();
                end
            end
            if out.Phase=="landing" && ~obj.LandingMode, obj.setLandingMode(true); end
            obj.AppliedWarp=out.Warp;
            dt=min(out.MaxStepSeconds,elapsed*out.Warp);
            if fixedStep, dt=out.MaxStepSeconds; end
            if out.Coast && dt>5
                boundary=obj.Model.coast(dt);
                if boundary.Kind=="atmosphere"
                    obj.stopAutomatic("已到达"+boundary.BodyName+"的大气边界。自动滑行结束，可继续手动飞行。");
                    obj.Running=false; obj.AppliedWarp=0;
                end
            elseif dt>0
                obj.Model.step(dt,out.Controls);
            end
        end

        function updateTaskUI(obj,snapshot,brief,forceUI)
            mission=obj.Missions.describe(snapshot); auto=obj.Autopilot.describe();
            plan=obj.Maneuver.ExecutionPlan;
            canWarp=obj.Screen=="flight" && ~isempty(plan) && plan.Epoch>snapshot.State.t+10;
            tab=obj.App.SideTabs.SelectedTab;
            if forceUI || isequal(tab,obj.MissionPanel.Tab) || isequal(tab,obj.App.LogTab) || isequal(tab,obj.App.TrainingTab)
                obj.MissionPanel.update(mission,auto,isfile(obj.QuickFile),canWarp);
            end
            configurable=obj.Screen=="assembly" && brief.Allowed.Configure;
            obj.FlightDeck.update(snapshot);
            obj.WorkshopPages.Visible=matlab.lang.OnOffSwitchState(configurable);
            obj.updateWorkshopRack();
            obj.WorkshopNotice.Visible=matlab.lang.OnOffSwitchState(~configurable);
            obj.CraftPreset.Enable=matlab.lang.OnOffSwitchState(configurable);
            if isfield(snapshot.Craft,'AxialParts') && any(string(snapshot.Craft.AxialParts)=="深空着陆器")
                obj.CraftPreset.Value='heavy';
            elseif isfield(snapshot.Craft,'Lander'), obj.CraftPreset.Value='lander';
            else, obj.CraftPreset.Value='return'; end
            obj.GroundButton.Enable=matlab.lang.OnOffSwitchState(obj.LandingMode && obj.Screen~="debrief");
            obj.GroundButton.BackgroundColor=[.16 .19 .22]; obj.GroundButton.FontColor=[.9 .93 .95];
            if strcmp(obj.SASMode,'surface-retrograde')
                c=msp.palette(); obj.GroundButton.BackgroundColor=c.primary; obj.GroundButton.FontColor=c.onPrimary;
            end
            title="自由飞行";
            if brief.IsPractice, title="练习初态 · 自由飞行"; end
            if mission.SelectedId~=""
                title=mission.Name;
                if mission.Completed, title=title+"  ✓"; end
            end
            if string(obj.App.MissionLabel.Text)~=title, obj.App.MissionLabel.Text=title; end
            if isfield(snapshot.Craft,'Lander') && snapshot.State.stage<=2 && ...
                    ismember(obj.Screen,["assembly","launchpad"])
                obj.App.StageLabel.Text='双级火箭  /  巡游着陆器';
                obj.App.ObjectiveLabel.Text='将着陆器送入轨道，选择目标并准备动力着陆。';
                obj.App.MissionDetailsArea.Value=strrep(obj.App.MissionDetailsArea.Value, ...
                    '并保留返回燃料','并为轨道机动和着陆预留燃料');
            end
            if mission.SelectedId~="" && ismember(obj.Screen,["assembly","launchpad"])
                obj.App.ObjectiveLabel.Text=mission.Description;
            end
            if auto.Active
                obj.App.HintLabel.Text=auto.Status;
                obj.App.StatusLabel.Text=auto.Status;
                obj.App.ThrottleLabel.Text=sprintf('自动油门  %.0f%%',obj.App.ThrottleSlider.Value);
            end
            if isfield(snapshot.Craft,'StackStages')
                n=numel(snapshot.Craft.StackStages);
                if snapshot.State.stackIndex<=n
                    obj.App.StageLabel.Text=sprintf('当前级  %d / %d',snapshot.State.stackIndex,n);
                else
                    obj.App.StageLabel.Text='独立返回舱';
                end
            end
            if mission.SelectedId~="" && brief.IsTerminal
                result="任务未完成";
                if mission.Completed, result="任务完成"; end
                obj.App.DebriefTitle.Text=result+" · "+mission.Name;
            end
        end

        function ready=ensureQueue(obj)
            ready=~obj.Upgrading;
            if ~ready || isa(obj.Maneuver,'msp.ManeuverQueue'), return; end
            % MATLAB updates methods of already open apps. Preserve their
            % physical state and execution counter while replacing the old
            % single-slot view and renderer with queue-aware instances.
            obj.Upgrading=true; obj.Running=false;
            restart=~isempty(obj.Loop) && isvalid(obj.Loop) && strcmp(obj.Loop.Running,'on');
            if restart, stop(obj.Loop); end
            try
                queue=msp.ManeuverQueue.fromGuidance(obj.Maneuver,obj.Model.snapshot());
                draft=[obj.PlannerPanel.DelayField.Value,obj.PlannerPanel.TangentialField.Value, ...
                    obj.PlannerPanel.RadialField.Value,obj.PlannerPanel.NormalField.Value];
                pages=obj.PlannerPanel.Tab.Parent;
                delete(obj.PlannerPanel); delete(obj.Renderer);
                obj.PlannerPanel=msp.ManeuverPanel(pages,@(name)obj.action(name));
                [obj.Renderer,obj.App.SceneAxes]=msp.SceneRenderer.layered(obj.App.SceneAxes);
                obj.ForecastConnected=false;
                obj.Maneuver=queue;
                obj.PlannerPanel.DelayField.Value=draft(1);
                obj.PlannerPanel.TangentialField.Value=draft(2);
                obj.PlannerPanel.RadialField.Value=draft(3);
                obj.PlannerPanel.NormalField.Value=draft(4);
                obj.Keys=strings(0,1); obj.ThrottleKeys=strings(0,1);
                obj.PointerKind=""; obj.Dragging=false; obj.NodeDragging=false; obj.EpochDragging=false;
                obj.LastError=""; obj.Dirty=true; obj.Clock=tic;
                obj.Notice="机动队列已就绪，当前飞行已暂停。";
                obj.Upgrading=false;
                if restart, start(obj.Loop); end
            catch ex
                obj.Upgrading=false;
                rethrow(ex);
            end
        end

        function plan=predictionPlan(obj,snapshot)
            % Prediction starts with the actual current state and only the
            % impulse still outstanding; an executed node is never replayed.
            plan=obj.Maneuver.snapshotPlans(snapshot);
        end

        function scheduleMapForecast(obj,snapshot,nodes,token)
            % A reset may supersede work already queued by the old renderer.
            % Generated task generations suppress its late callback.
            obj.App.cancelMapForecast();
            obj.App.startMapForecast(snapshot,nodes,token);
        end

        function [plans,index,forecasts,editable]=displayManeuvers(obj,snapshot,forecasts)
            plans=obj.Maneuver.Plans; index=obj.Maneuver.SelectedIndex;
            editable=~obj.Autopilot.Active;
            if editable, return; end
            [plan,forecast]=obj.Autopilot.preview(snapshot);
            plans={}; forecasts={}; index=0;
            if ~isempty(plan)
                plans={plan}; forecasts={forecast}; index=1;
            end
        end

        function computeTransfer(obj,action)
            obj.Running=false; obj.releaseKeys(); obj.cancelMapPointer();
            obj.App.ViewDropDown.Value='orbit'; obj.TransferPanel.select();
            obj.TransferBusy=true;
            obj.TransferPanel.update(struct('Busy',true,'Status',"正在计算目标轨迹…"));
            drawnow;
            if obj.Closed, obj.TransferBusy=false; return; end
            try
                snapshot=obj.Model.snapshot(); settings=obj.TransferPanel.values();
                plan=obj.predictionPlan(snapshot);
                if action=="transfer-search"
                    obj.Transfer.search(snapshot,settings,plan);
                    obj.Tutorial.Guide.performed("transfer-searched");
                else
                    obj.Transfer.analyze(snapshot,settings,plan);
                end
                if obj.Transfer.Kind=="candidate", obj.Renderer.setEncounter(obj.Transfer.Encounter);
                else, obj.Renderer.setEncounter([]); end
                obj.Renderer.setMapFocus('system');
            catch ex
                obj.Notice=string(ex.message);
            end
            obj.TransferBusy=false; obj.Clock=tic;
        end

        function applyTransfer(obj,action)
            snapshot=obj.Model.snapshot(); settings=obj.TransferPanel.values();
            livePlan=obj.predictionPlan(snapshot);
            if action=="transfer-depart"
                plan=obj.Transfer.departure(snapshot,settings,livePlan);
            else
                plan=obj.Transfer.capture(snapshot,settings,livePlan);
            end
            obj.Running=false; obj.releaseKeys(); obj.cancelMapPointer();
            obj.Maneuver.build(snapshot,plan.Epoch-snapshot.State.t,plan.Components);
            obj.NodeExpanded=true;
            obj.Renderer.setManeuverQueue(obj.Maneuver.Plans,obj.Maneuver.SelectedIndex, ...
                            obj.predictionPlan(obj.Model.snapshot()));
            obj.Renderer.setManeuverExpanded(true);
            obj.syncManeuverFields(); obj.App.ViewDropDown.Value='orbit';
            obj.Notice="机动节点已建立；对准、点火时机与油门由你控制。";
            try
                obj.Transfer.analyze(snapshot,settings,obj.predictionPlan(snapshot));
                obj.Renderer.setEncounter([]);
            catch ex
                % A follow-up forecast failure must not hide a successfully
                % applied node or leave its controls unrefreshed.
                obj.Transfer.reset(); obj.Renderer.setEncounter([]);
                obj.Notice="机动节点已建立；交会预测未完成："+string(ex.message);
            end
        end

        function showMapAction(obj,command,point,epoch)
            obj.MapAction=command; obj.MapActionEpoch=epoch;
            switch command
                case "add", label='添加机动节点';
                case "move", label='移动机动节点到此处';
                otherwise, label='删除机动节点';
            end
            bounds=obj.App.UIFigure.Position(3:4);
            extent=obj.MapActionButton.Position(3:4);
            x=max(8,min(bounds(1)-extent(1)-8,point(1)+12));
            y=max(8,min(bounds(2)-extent(2)-8,point(2)+12));
            obj.MapActionButton.Text=label;
            obj.MapActionButton.Position(1:2)=[x y];
            obj.MapActionButton.Visible='on';
        end

        function hideMapAction(obj)
            obj.MapAction=""; obj.MapActionEpoch=NaN;
            if ~isempty(obj.MapActionButton) && isvalid(obj.MapActionButton)
                obj.MapActionButton.Visible='off';
            end
        end

        function applyEpochDrag(obj,point)
            [epoch,position,hit]=obj.Renderer.pickOrbit(point,Inf);
            if ~hit || isempty(obj.Maneuver.Plan), return; end
            epoch=max(obj.Model.State.t+.01,min(obj.Model.State.t+msp.ManeuverPlanner.MaximumDelay,epoch));
            plan=obj.Maneuver.Plan; plan.Epoch=epoch; plan.Position=position;
            obj.DragDraft=plan; obj.Renderer.updateManeuverDraft(plan);
            obj.showDragValues(plan);
            drawnow limitrate nocallbacks;
        end

        function cancelMapPointer(obj)
            if obj.BranchIndex>0
                obj.Renderer.moveBranch(obj.BranchIndex,[0;0]); obj.BranchIndex=0;
                obj.Renderer.snapInterface([]); obj.HeldSequence=[]; obj.Dirty=true;
                if isgraphics(obj.WorkshopPanel)
                    draft=getappdata(obj.WorkshopPanel,'DraftSequence');
                    if ~isempty(draft), obj.StagingPanel.update(draft); end
                end
            end
            if obj.DragPart~=""
                obj.DragPart=""; obj.Renderer.snapInterface([]);
            end
            hadDraft=~isempty(obj.DragDraft);
            obj.PointerKind=""; obj.ClickEpoch=NaN;
            obj.NodeDragging=false; obj.EpochDragging=false; obj.Dragging=false;
            obj.DragDraft=[];
            obj.Renderer.endManeuverDrag(); obj.Renderer.endOrbitNodeDrag();
            if hadDraft
                obj.syncManeuverFields();
                obj.Renderer.setManeuverQueue(obj.Maneuver.Plans,obj.Maneuver.SelectedIndex, ...
                    obj.predictionPlan(obj.Model.snapshot()));
                obj.Dirty=true;
            end
        end

        function syncCameraControl(obj)
            view=string(obj.App.ViewDropDown.Value); control=obj.App.CameraDropDown;
            if obj.CameraControlsView~=view
                obj.cancelMapPointer(); obj.hideMapAction();
                obj.releaseKeys();
                obj.NodeDragging=false; obj.Dragging=false; obj.Renderer.endManeuverDrag();
                control.ItemsData={};
                if view=="orbit"
                    labels={'聚焦星球','聚焦航天器','聚焦机动点'};
                    values={'planet','craft','maneuver'};
                    if isfield(obj.Model.World,'System')
                        bodies=obj.Model.World.System.Bodies;
                        labels=[labels {'全系统'} cellstr("聚焦 "+string({bodies.Name}))];
                        values=[values {'system'} cellstr("body:"+string({bodies.Id}))];
                    end
                    control.Items=labels;
                    control.ItemsData=values;
                    control.Tooltip='地图环绕的中心；航天器焦点随飞行移动，机动点需先创建。';
                else
                    control.Items={'跟随镜头','环绕镜头'};
                    control.ItemsData={'chase','orbit'};
                    control.Tooltip='飞行镜头模式；地图使用独立的聚焦目标。';
                end
                obj.CameraControlsView=view;
            end
            if view=="orbit"
                control.Value=char(obj.Renderer.MapFocus);
            else
                control.Value=char(obj.FlightCameraMode);
            end
        end

        function applyManeuverDrag(obj,point)
            components=obj.Renderer.dragManeuver(point);
            if isempty(components), return; end
            delay=obj.NodeDragEpoch-obj.Model.State.t;
            if delay< -1e-8 || delay>msp.ManeuverPlanner.MaximumDelay, return; end
            plan=obj.Maneuver.Plan; plan.Components=components;
            plan.DeltaVelocity=plan.Basis*components; plan.DeltaVRequired=norm(plan.DeltaVelocity);
            obj.DragDraft=plan; obj.Renderer.updateManeuverDraft(plan);
            obj.showDragValues(plan);
            drawnow limitrate nocallbacks;
        end

        function showDragValues(obj,plan)
            obj.PlannerPanel.DelayField.Value=max(0,plan.Epoch-obj.Model.State.t);
            obj.PlannerPanel.TangentialField.Value=plan.Components(1);
            obj.PlannerPanel.RadialField.Value=plan.Components(2);
            obj.PlannerPanel.NormalField.Value=plan.Components(3);
        end

        function commitManeuverDrag(obj)
            if isempty(obj.DragDraft), return; end
            draft=obj.DragDraft; obj.DragDraft=[];
            % Numerical propagation is performed once, not for every pointer
            % sample. A failed edit leaves the original queue intact.
            try
                if obj.EpochDragging
                    obj.Maneuver.retime(obj.Model.snapshot(),draft.Epoch);
                elseif obj.NodeDragging
                    obj.Maneuver.build(obj.Model.snapshot(),max(0,draft.Epoch-obj.Model.State.t),draft.Components);
                end
                obj.Notice="机动计划已更新；点火仍由你控制。";
            catch ex
                obj.Notice=string(ex.message);
            end
            obj.syncManeuverFields();
            obj.Renderer.setManeuverQueue(obj.Maneuver.Plans,obj.Maneuver.SelectedIndex, ...
                obj.predictionPlan(obj.Model.snapshot()));
            obj.Dirty=true;
        end
        function releaseKeys(obj,clearLatches)
            obj.Keys=strings(0,1); obj.ThrottleKeys=strings(0,1);
            if nargin>1 && clearLatches
                obj.LatchedActions=strings(0,1);
                obj.cancelMapPointer(); obj.hideMapAction();
            end
        end

        function syncManeuverFields(obj)
            plan=obj.Maneuver.Plan;
            if isempty(plan), return; end
            obj.PlannerPanel.DelayField.Value=max(0,plan.Epoch-obj.Model.State.t);
            obj.PlannerPanel.TangentialField.Value=plan.Components(1);
            obj.PlannerPanel.RadialField.Value=plan.Components(2);
            obj.PlannerPanel.NormalField.Value=plan.Components(3);
        end

        function adjustThrottle(obj)
            if isempty(obj.ThrottleKeys) || obj.Screen=="debrief", return; end
            if isempty(obj.ThrottleClock), obj.ThrottleClock=tic; end
            elapsed=toc(obj.ThrottleClock); obj.ThrottleClock=tic;
            direction=double(ismember('shift',obj.ThrottleKeys))-double(ismember('control',obj.ThrottleKeys));
            if direction==0, return; end
            if strcmp(obj.SASMode,'ascent'), obj.SASMode='hold'; end
            obj.App.ThrottleSlider.Value=max(0,min(100,obj.App.ThrottleSlider.Value+30*elapsed*direction));
            obj.Dirty=true;
        end

        function updateOrbitInstruments(obj,g)
            a=obj.App;
            fraction=0; active=g.HasPlan && ~ismember(g.Phase,["invalid","draft"]);
            if active
                total=g.PlannedDV;
                if total>0, fraction=1-g.RemainingDV/total; end
            end
            obj.ManeuverMeter.update(fraction,active);
            if ~g.HasPlan
                a.ManeuverCountdownLabel.Text='无机动节点';
                a.ManeuverRemainingLabel.Text='Δv  —';
                a.ManeuverAlignmentLabel.Text='偏差 —';
                a.ManeuverGuidanceLabel.Text='按 N 规划；顺行、径向与法向 Δv 可以组合。';
            else
                a.ManeuverCountdownLabel.Text=sprintf('T%+.1f s',-g.TimeToNode);
                a.ManeuverRemainingLabel.Text=sprintf('余 %.1f m/s',g.RemainingDV);
                a.ManeuverAlignmentLabel.Text=sprintf('偏差 %.1f°',g.AlignmentDeg);
                burn="预计燃烧 —";
                if isfinite(g.BurnSeconds)
                    basis="满推力";
                    if g.BurnEstimateMode=="current", basis="当前推力"; end
                    burn=string(sprintf('预计燃烧 %.1f s（%s）',g.BurnSeconds,basis));
                end
                a.ManeuverGuidanceLabel.Text=burn+newline+g.Status+newline+g.Warning;
            end
        end

        function updateSASButtons(obj,canAlign)
            a=obj.App;
            selected=string(obj.SASMode);
            if ~isempty(obj.Autopilot) && obj.Autopilot.Active, selected=string(obj.Model.State.sas); end
            buttonState=[selected;string(canAlign);obj.Screen];
            if isequal(buttonState,obj.SASButtonState), return; end
            obj.SASButtonState=buttonState;
            colors=msp.palette();
            for k=1:9
                button=a.(sprintf('SASModeButton%d',k));
                mode=extractAfter(string(button.Tag),'sas-');
                button.BackgroundColor=[.16 .19 .22]; button.FontColor=[.9 .93 .95];
                if selected==mode
                    button.BackgroundColor=colors.primary; button.FontColor=colors.onPrimary;
                end
                if mode=="maneuver", button.Enable=matlab.lang.OnOffSwitchState(canAlign); end
                if mode~="maneuver", button.Enable=matlab.lang.OnOffSwitchState(obj.Screen~="debrief"); end
            end
            a.AutoAscentButton.Enable=matlab.lang.OnOffSwitchState(obj.Screen~="debrief");
            a.AutoAscentButton.BackgroundColor=[.16 .19 .22]; a.AutoAscentButton.FontColor=[.9 .93 .95];
            if selected=="ascent"
                a.AutoAscentButton.BackgroundColor=colors.primary;
                a.AutoAscentButton.FontColor=colors.onPrimary;
            end
        end
        function showNotice(obj,message)
            obj.Notice=string(message); obj.Clock=tic; obj.Dirty=true;
            obj.refresh();
        end

        function pending=hasPendingConfiguration(obj)
            a=obj.App; c=obj.Model.Craft;
            draft=[a.PayloadField.Value a.Fuel1Field.Value a.Fuel2Field.Value];
            active=[c.PayloadMass c.Fuel1 c.Fuel2];
            pending=any(abs(draft-active)>1e-9.*max(1,abs(active)));
        end

        function updateMissionUI(obj,brief,snapshot)
            a=obj.App; c=msp.palette();
            preparing=ismember(obj.Screen,["assembly","launchpad"]);
            configurable=obj.Screen=="assembly" && brief.Allowed.Configure;
            training=ismember(obj.Screen,["assembly","debrief"]);
            pending=obj.hasPendingConfiguration();
            a.PhaseLabel.Text=brief.Title;
            a.ObjectiveLabel.Text=brief.Objective;
            a.HintLabel.Text=brief.Hint;
            if preparing
                a.OrbitLabel.Text=sprintf('起飞质量 %.2f t   满推力 TWR %.2f\n理想真空 Δv %.0f m/s', ...
                    brief.Preflight.Mass/1000,brief.Preflight.TWR,brief.Preflight.DeltaV);
                a.StageLabel.Text='双级火箭  /  返回舱';
                details=brief.Preflight.Checks;
                if obj.Screen=="assembly"
                    a.PhaseLabel.Text='装配准备';
                    a.HintLabel.Text='设计就绪后可前往发射台。修改火箭请进入「装配」。';
                    a.LaunchButton.Text='前往发射台';
                else
                    a.PhaseLabel.Text='发射台就绪';
                    a.HintLabel.Text='选择手动驾驶或自动入轨。点火后任务开始，配置将锁定。';
                    a.LaunchButton.Text='点火起飞  Enter';
                end
                if pending
                    details=["待应用：修改后的配置尚未装载。";details];
                    a.HintLabel.Text='先应用修改后的火箭设计，再前往发射台。';
                elseif ~brief.Preflight.Ready
                    a.HintLabel.Text=brief.Preflight.Checks(1)+" 仍可点火尝试，或返回调整设计。";
                end
                a.MissionDetailsArea.Value=cellstr(details);
                a.LaunchButton.Enable=matlab.lang.OnOffSwitchState(brief.Allowed.Launch && ~pending);
            else
                a.LaunchButton.Text=brief.PrimaryLabel;
                actionable=ismember(brief.PrimaryAction,["stage","chute","reset","ignite"]);
                a.LaunchButton.Enable=matlab.lang.OnOffSwitchState(actionable);
                if brief.IsTerminal
                    a.MissionDetailsArea.Value=cellstr(brief.Result.Details);
                else
                    rcsStatus="关闭";
                    if snapshot.State.rcsEnabled, rcsStatus="开启"; end
                    if snapshot.State.rcsFuel<=0, rcsStatus="耗尽"; end
                    sources="反作用轮";
                    if snapshot.Telemetry.thrust>0, sources=sources+" + 推力矢量"; end
                    if snapshot.State.rcsEnabled && snapshot.State.rcsFuel>0
                        sources=sources+" + RCS";
                    end
                    details=["姿控："+sources; ...
                        string(sprintf('RCS %s · %.2f kg  [R 开关]',rcsStatus,snapshot.State.rcsFuel))];
                    if snapshot.State.stage==3, details=[brief.Reasons.Chute;details]; end
                    a.MissionDetailsArea.Value=cellstr(details(details~=""));
                end
            end
            a.PauseButton.Enable=matlab.lang.OnOffSwitchState( ...
                (brief.Allowed.Pause || obj.Autopilot.Active) && obj.Screen=="flight");
            a.StageButton.Enable=matlab.lang.OnOffSwitchState(brief.Allowed.Stage && obj.Screen=="flight");
            a.ChuteButton.Enable=matlab.lang.OnOffSwitchState(brief.Allowed.Chute && obj.Screen=="flight");
            a.StageButton.Tooltip=brief.Reasons.Stage;
            a.ChuteButton.Tooltip=brief.Reasons.Chute;
            a.HangarButton.Enable=matlab.lang.OnOffSwitchState(obj.Screen~="flight");
            for name=["ApplyCraftButton","PayloadField","Fuel1Field","Fuel2Field"]
                a.(name).Enable=matlab.lang.OnOffSwitchState(configurable);
            end
            for name=["OrbitPracticeButton","ReturnPracticeButton","LoadButton"]
                a.(name).Enable=matlab.lang.OnOffSwitchState(training);
            end
            a.ResetButton.Enable=matlab.lang.OnOffSwitchState(obj.Screen~="assembly");
            a.SaveButton.Enable=matlab.lang.OnOffSwitchState(~preparing || snapshot.State.launched);
            a.ThrottleSlider.Enable=matlab.lang.OnOffSwitchState(obj.Screen~="debrief" && snapshot.State.stage<3);
            a.WarpDropDown.Enable=matlab.lang.OnOffSwitchState(obj.Screen=="flight");
            progress=[brief.ProgressStages(:);brief.ProgressStates(:)];
            if ~isequal(progress,obj.ProgressStates)
                for k=1:4
                    label=a.(sprintf('Progress%dLabel',k));
                    label.Text=sprintf('0%d  %s',k,brief.ProgressStages(k));
                    label.BackgroundColor=[.11 .14 .18]; label.FontColor=[.56 .62 .68];
                    switch brief.ProgressStates(k)
                        case 'current'
                            label.BackgroundColor=[.06 .25 .28]; label.FontColor=c.primary;
                        case 'done'
                            label.FontColor=c.success; label.Text=label.Text+"  ✓";
                        case 'skipped'
                            label.Text=label.Text+"  练习";
                    end
                end
                obj.ProgressStates=progress;
            end
            a.DebriefPanel.Visible=matlab.lang.OnOffSwitchState(obj.Screen=="debrief");
            if brief.IsTerminal
                a.DebriefTitle.Text=brief.Result.Title;
                a.DebriefDetails.Value=cellstr(brief.Result.Details);
                a.DebriefHint.Text=brief.Result.RetryHint;
                a.DebriefTitle.FontColor=c.success;
                if snapshot.State.phase=="crashed", a.DebriefTitle.FontColor=c.error; end
            end
        end

        function c=readControls(obj)
            k=obj.Keys;
            c=struct('throttle',obj.App.ThrottleSlider.Value/100, ...
                'pitch',double(ismember('s',k))-double(ismember('w',k)), ...
                'yaw',double(ismember('d',k))-double(ismember('a',k)), ...
                'roll',double(ismember('e',k))-double(ismember('q',k)), ...
                'sas',string(obj.SASMode));
            if c.sas=="maneuver"
                guidance=obj.Maneuver.describe(obj.Model.snapshot());
                if guidance.CanAlign
                    c.targetDirection=guidance.TargetDirection;
                else
                    c.sas="hold"; obj.SASMode='hold';
                end
            end
        end
        function clearFlight(obj)
            obj.cancelMapPointer(); obj.hideMapAction(); obj.NodeExpanded=true;
            obj.Keys=strings(0,1); obj.Log=strings(0,1); obj.LastMessage="";
            obj.Notice=""; obj.LastError="";
            obj.stopAutomatic("已重新开始飞行。"); obj.WarpTarget=NaN;
            obj.Autopilot.clearLog();
            if ~isempty(obj.Missions)
                selected=obj.Missions.SelectedId; target=obj.Missions.TargetId;
                obj.Missions.select(selected,target,obj.Model.snapshot());
            end
            obj.TelemetryPanel.reset(); obj.releaseKeys(); obj.Maneuver.clear(); obj.Transfer.reset();
            obj.Renderer.reset(); obj.resetFlightCamera(); obj.Dragging=false;
            obj.NodeDragging=false; obj.NodeDragEpoch=NaN;
            obj.App.ThrottleSlider.Value=0; obj.App.WarpDropDown.Value='1';
            obj.App.ViewDropDown.Value='flight';
            obj.SASMode='hold'; obj.Clock=tic;
        end
        function syncConfiguration(obj,selectWorkshop)
            if nargin<2, selectWorkshop=true; end
            a=obj.App; c=obj.Model.Craft; w=obj.Model.World;
            obj.PlannerPanel.setComponentLimit(msp.ManeuverPlanner.componentLimit(w));
            a.PayloadField.Value=c.PayloadMass;
            editable=matlab.lang.OnOffSwitchState(~isfield(c,'StackStages') && ~isfield(c,'AxialFuel'));
            a.Fuel1Field.Visible=editable; a.Fuel2Field.Visible=editable;
            a.Fuel1Caption.Visible=editable; a.Fuel2Caption.Visible=editable;
            a.Fuel1Field.Value=c.Fuel1; a.Fuel2Field.Value=c.Fuel2;
            a.RadiusField.Value=w.Radius/1000;
            a.GravityField.Value=w.Mu/w.Radius^2;
            a.AtmosphereField.Value=w.AtmosphereHeight/1000;
            if obj.Screen=="assembly"
                obj.WorkshopPages.Visible='on';
                obj.resetWorkshop(selectWorkshop);
            else
                % Hidden workshop axes have no drawable viewport in flight.
                obj.WorkshopDirty=false; obj.Renderer.setAssemblyDraft([],0);
            end
            obj.WorldInfo.setWorld(w);
            obj.TransferPanel.setTargets(obj.Model.snapshot());
        end
        function s=runStatus(obj)
            if obj.Running, s=sprintf('运行中 · 当前倍率 %g×',obj.AppliedWarp); else, s="已暂停"; end
            if strcmp(obj.SASMode,'ascent'), s=s+" · 自动入轨"; end
            if obj.AutoPlanning, s="正在计算自动机动";
            elseif ~isempty(obj.Autopilot) && obj.Autopilot.Active, s=s+" · 自动任务"; end
        end
        function haltOnError(obj,message)
            obj.LastError=string(message); obj.Running=false; obj.Dirty=false;
            if ~obj.Closed && isvalid(obj.App.UIFigure)
                obj.App.StatusLabel.Text="运行暂停："+obj.LastError;
            end
            warning('msp:Runtime','%s',message);
        end
        function saveFlight(obj)
            obj.Running=false;
            [f,p]=uiputfile('*.mat','保存飞行','msp-flight.mat');
            if isequal(f,0), return; end
            checkpoint=obj.checkpoint();
            save(fullfile(p,f),'checkpoint');
            obj.Log=[obj.Log;"已保存飞行："+string(f)];
            obj.App.EventsArea.Value=cellstr(obj.Log);
        end
        function loadFlight(obj)
            obj.Running=false;
            [f,p]=uigetfile('*.mat','读取飞行');
            if isequal(f,0), return; end
            data=load(fullfile(p,f));
            if isfield(data,'checkpoint')
                obj.restoreCheckpoint(data.checkpoint);
            elseif isfield(data,'flight')
                candidate=msp.Simulation(); candidate.importState(data.flight);
                obj.stopAutomatic("已读取旧版飞行存档。"); obj.Model=candidate;
                obj.Missions=msp.MissionTracker(msp.MissionDefinition.loadStartup(candidate.World));
                delete(obj.MissionPanel);
                obj.MissionPanel=obj.makeMissionPanel(obj.Missions.Pack,candidate.World,@(name)obj.action(name));
                obj.clearFlight(); obj.syncConfiguration();
                obj.Screen="flight";
                if obj.Model.State.phase=="pad", obj.Screen="launchpad"; end
                obj.App.SideTabs.SelectedTab=obj.MissionPanel.Tab;
                obj.App.ThrottleSlider.Value=100*obj.Model.State.throttle;
                obj.SASMode=char(obj.Model.State.sas);
                if strcmp(obj.SASMode,'maneuver'), obj.SASMode='hold'; end
            else
                error('msp:Save','不是 MSP 飞行存档。');
            end
            obj.Log="已读取飞行："+string(f);
        end
    end
    methods (Static,Access=private)
        function ui=validateCheckpointUI(ui)
            choices=struct('SASMode',["hold","manual","prograde","retrograde","normal", ...
                "antinormal","radial","antiradial","ascent","maneuver","surface-retrograde"], ...
                'View',["flight","orbit"],'Camera',["chase","orbit"]);
            for name=["SASMode","View","Camera"]
                if ~isfield(ui,name), continue; end
                value=ui.(name);
                valid=(ischar(value) && isrow(value)) || (isstring(value) && isscalar(value) && ~ismissing(value));
                if ~valid || ~ismember(string(value),choices.(name))
                    error('msp:Checkpoint','存档中的 %s 界面设置无效。',name);
                end
                ui.(name)=string(value);
            end
            if isfield(ui,'LandingMode') && ~(islogical(ui.LandingMode) && isscalar(ui.LandingMode))
                error('msp:Checkpoint','存档中的着陆模式无效。');
            end
            if isfield(ui,'Throttle') && ~(isnumeric(ui.Throttle) && isreal(ui.Throttle) && ...
                    isscalar(ui.Throttle) && isfinite(ui.Throttle) && ui.Throttle>=0 && ui.Throttle<=100)
                error('msp:Checkpoint','存档中的油门设置无效。');
            end
        end

        function s=heightText(h)
            if ~isfinite(h), s='—'; else, s=sprintf('%.1f km',h/1000); end
        end
    end
end
