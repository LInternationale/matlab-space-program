classdef SceneRenderer < handle
    %SCENERENDERER Persistent native graphics for flight and orbital views.
    % State positions are SI inertial; quaternion is scalar-first body to world.
    properties (SetAccess = private)
        MapFocus = "planet"
    end
    properties (Access = private)
        Axes
        Palette
        FlightGroup
        OrbitGroup
        Encounter
        LiveEncounters
        RocketGroup
        AssemblyParts = []
        AssemblyIndex = 0
        StackKey = ""
        StackGroup
        StackBase
        StackHighlight
        StackSocket
        BoosterGroup
        UpperGroup
        CapsuleGroup
        LanderGroup
        FairingGroup
        LandingCueGroup
        LandingGrid
        LandingShadow
        LandingGridFixed = []
        LandingGridAnchor = []
        LandingGridBody = ""
        LandingGridRadius = NaN
        FlameGroup
        ChuteGroup
        ChuteCanopy
        ChuteRopes
        ChuteTheta
        ChutePhi
        Ground
        Pad
        PadMark
        FlightGlobe
        FlightGlobeTransform
        FlightGlobeTexture = []
        FlightGlobeBounds = []
        Celestials
        MapLight
        BackgroundLight
        MapCompanions
        BackgroundAxes
        DesignAxes = false
        ViewHost
        PlanetVertices
        PlanetGridSize
        Globe
        GraticuleGroup
        MapGlobeFrame
        HomeMapDaylight = []
        MapGlobeBasis = []
        MapAtmosphereRatio = NaN
        Atmosphere
        PredictedOrbit
        Prediction = []
        PredictionWorld = []
        PredictionSource = []
        PredictionRevision = 0
        PredictionClock = []
        PlannedPrediction = []
        PlannedSource = []
        PlannedCoast = zeros(3,0)
        ExecutionPlan = []
        GeometryOnlyManeuver = false
        QueuePlans = {}
        QueueForecasts = {}
        SelectedQueueIndex = 0
        QueueMarkers = gobjects(0)
        QueueLabels = gobjects(0)
        Route = []
        MapTrajectory = zeros(3,0)
        MapEncounterPoints = zeros(3,0)
        MapNearDistance = 0
        MapDistance = NaN
        MapSystemFrameReady = false
        MapSystemCenter = [0 0 0]
        MapSystemRadius = 1.4
        MapBodyCenters = zeros(3,1)
        MapBodyRadii = 1
        MapBaseExtent = 1.4
        MapReady = false
        MapPredictionRevision = -1
        ManeuverEditable = true
        ManeuverDraft = false
        ForecastPending = false
        ForecastScheduler = []
        ForecastInFlight = false
        ForecastRequestIsDraft = false
        DraftRenderedKey = {}
        ForecastToken = 0
        ForecastClock = []
        ForecastRefreshSeconds = .35
        ForecastNodes = {}
        ForecastPickEnabled = true
        ForecastHasResult = false
        ForecastError = ""
        QueueMode = false
        ManeuverGroup
        ManeuverPath
        ManeuverCoast
        ManeuverNode
        ManeuverDirection
        ManeuverHandles
        ManeuverPlan = []
        ManeuverExpanded = true
        OrbitNodeDragCapture = []
        ManeuverDragCapture = []
        ManeuverDragLimits = []
        ManeuverDragCameraPosition = []
        ManeuverDragCameraTarget = []
        ManeuverDragHandle = []
        ManeuverDragBaseLength = []
        ManeuverDragDisplayLength = []
        ManeuverDragStyle = []
        OrbitTrail
        HistoryTrail
        CraftMarker
        RadialLine
        WorldLabel
        ViewLabel
        BackgroundContainer
        BackgroundColor
        LastSnapshot
        ViewMode = "flight"
        CameraMode = "chase"
        Azimuth = -55
        Elevation = 8
        ZoomFactor = 1
        CameraAdjusted = false
        FlightCamera = []
        SpaceFramed = false
        History = zeros(3,0)
        HistoryTimes = zeros(1,0)
        LastTime = -inf
        GroundSampleKey = {}
        GroundPoints = []
        PadVertices
        LaunchDirection = []
        LaunchPadEnabled = false
    end

    methods
        function obj = SceneRenderer(ax,flightOnly,background,designAxes)
            if nargin>=4, obj.DesignAxes=designAxes; end
            if nargin<2, flightOnly=false; end
            if nargin<3
                % A caller-supplied foreground must retain its public handle.
                % Move the empty axes once into a permanent sized viewport.
                parent=ax.Parent;
                obj.ViewHost=uipanel(parent,'BorderType','none','Tag','msp-layered-viewport');
                msp.SceneRenderer.matchPlacement(obj.ViewHost,ax);
                canvas=uigridlayout(obj.ViewHost,[1 1],'Padding',[0 0 0 0]);
                background=uiaxes(canvas); background.Layout.Row=1; background.Layout.Column=1;
                ax.Parent=canvas; ax.Layout.Row=1; ax.Layout.Column=1;
            end
            obj.BackgroundAxes=background;
            obj.Axes = ax;
            obj.Palette = struct('space',[.025 .044 .072], ...
                'sky',[.16 .36 .51], 'ocean',[.055 .20 .30], ...
                'land',[.15 .29 .25], 'primary',[.30 .86 .95], ...
                'warning',[1 .66 .20], 'white',[.88 .92 .94], ...
                'metal',[.24 .30 .35], 'ground',[.10 .20 .19]);
            cla(ax);
            % A 3-D axes Color paints projected box walls, not a viewport fill.
            % The dedicated scene grid supplies a rectangular background.
            % Box walls can hide a nearby metre-scale capsule when ground
            % geometry spans kilometres; distant patches can be far-clipped.
            if ~obj.DesignAxes
                hold(ax,'on');
                ax.Color='none'; ax.Visible='off'; ax.Box='off';
                ax.XGrid='off'; ax.YGrid='off'; ax.ZGrid='off';
                ax.DataAspectRatio=[1 1 1]; ax.Projection='perspective';
                ax.SortMethod='depth'; ax.Clipping='off';
            end
            ax.Toolbar=[];
            ax.XAxis.Visible='off'; ax.YAxis.Visible='off'; ax.ZAxis.Visible='off';
            disableDefaultInteractivity(ax);
            obj.BackgroundColor = obj.Palette.space;
            if isprop(ax.Parent,'BackgroundColor')
                obj.BackgroundContainer = ax.Parent;
                obj.BackgroundContainer.BackgroundColor = obj.BackgroundColor;
            end
            obj.FlightGroup = hgtransform('Parent',ax);
            obj.OrbitGroup = hgtransform('Parent',ax,'Visible','off');
            obj.buildFlight(); obj.buildOrbit(flightOnly);
            if ~flightOnly
                obj.MapCompanions=msp.MapCompanions(obj.BackgroundAxes,obj.BackgroundLight,obj.OrbitGroup);
                obj.Encounter=msp.EncounterOverlay(obj.OrbitGroup, ...
                    struct('Color',obj.Palette.warning,'ChannelLabel',"转移方案"));
                obj.LiveEncounters=msp.LiveEncounterPreview(obj.OrbitGroup);
            end
            obj.Celestials=msp.CelestialRenderer(obj.OrbitGroup,obj.BackgroundAxes);
            obj.MapLight=light('Parent',ax,'Position',[-1 -2 4],'Style','infinite', ...
                'Color',[.96 .97 1]);
            obj.ViewLabel = text(ax,0,0,0,'FLIGHT / 追踪视角', ...
                'Units','data','Color',obj.Palette.white,'FontSize',12, ...
                'FontWeight','bold','VerticalAlignment','top','Interpreter','none', ...
                'Clipping','off','HitTest','off','PickableParts','none');
            if flightOnly
                obj.ViewLabel.Visible='off';
                obj.ZoomFactor=.72;
            end
            ax.XLim = [-60 60]; ax.YLim = [-60 60]; ax.ZLim = [-20 80];
        end

        function setMapInsets(obj,varargin)
            obj.MapCompanions.setInsets(varargin{:});
        end

        function updateFlightCamera(obj,snapshot,cameraMode)
            % Read the same physical snapshot and use the full chase-camera scene.
            % The monitor has its own orientation and no trajectory forecast.
            obj.LastSnapshot=snapshot; obj.CameraMode=string(cameraMode);
            obj.LaunchPadEnabled=snapshot.State.scenario=="pad";
            [changed,texture]=obj.Celestials.sync(snapshot);
            if changed && ~isempty(texture)
                obj.FlightGlobe.CData=texture;
                obj.FlightGlobeTexture=texture; obj.FlightGlobeBounds=[];
                obj.FlightGlobe.FaceLighting=obj.Celestials.homeLighting();
            end
            obj.updateFlight(snapshot);
        end

        function update(obj,snapshot,viewMode,cameraMode)
            if ~isgraphics(obj.Axes), return; end
            obj.LastSnapshot = snapshot;
            homeId="home";
            if isfield(snapshot.World,'BodyId'), homeId=string(snapshot.World.BodyId); end
            bodyData=struct('Kind',"celestial-body",'BodyId',homeId);
            obj.Globe.UserData=bodyData; obj.WorldLabel.UserData=bodyData;
            [textureChanged,homeTexture]=obj.Celestials.sync(snapshot);
            if textureChanged && ~isempty(obj.MapCompanions), obj.MapCompanions.configure(snapshot.World); end
            if textureChanged, obj.MapGlobeBasis=[]; end
            if textureChanged && ~isempty(homeTexture)
                obj.Globe.CData=homeTexture; obj.FlightGlobe.CData=homeTexture;
                obj.FlightGlobeTexture=homeTexture; obj.FlightGlobeBounds=[];
                obj.Globe.FaceLighting=obj.Celestials.homeLighting();
                [~,hasStar]=obj.Celestials.lightPosition();
                msp.CelestialRenderer.applyMapLighting(obj.Globe,hasStar);
                obj.HomeMapDaylight=[];
                if hasStar && strcmp(obj.Globe.FaceLighting,'gouraud')
                    obj.HomeMapDaylight=msp.MapDaylight(obj.Globe,snapshot.World.AtmosphereHeight>0);
                end
                obj.FlightGlobe.FaceLighting=obj.Celestials.homeLighting();
            end
            if startsWith(obj.MapFocus,"body:")
                [~,~,found]=obj.Celestials.bodyFocus(extractAfter(obj.MapFocus,"body:"));
                if ~found, obj.MapFocus="planet"; obj.MapDistance=NaN; end
            end
            obj.ViewMode = string(viewMode); obj.CameraMode = string(cameraMode);
            s = snapshot.State;
            if s.t < obj.LastTime || (s.t == 0 && obj.LastTime ~= 0)
                obj.History = zeros(3,0);
                obj.HistoryTimes = zeros(1,0);
                obj.LaunchDirection = [];
            end
            if isempty(obj.LaunchDirection)
                obj.LaunchDirection = s.r(:)/norm(s.r);
                obj.LaunchPadEnabled = string(s.phase) == "pad";
            end
            if s.t ~= obj.LastTime
                obj.History(:,end+1) = s.r(:);
                obj.HistoryTimes(end+1)=s.t;
                recent=obj.HistoryTimes>=s.t-600;
                obj.History=obj.History(:,recent); obj.HistoryTimes=obj.HistoryTimes(recent);
                if numel(obj.HistoryTimes)>2001
                    keep=unique(round(linspace(1,numel(obj.HistoryTimes),1501)));
                    obj.History=obj.History(:,keep); obj.HistoryTimes=obj.HistoryTimes(keep);
                end
                obj.LastTime = s.t;
            end
            inOrbit = obj.ViewMode == "orbit";
            if ~inOrbit, obj.endManeuverDrag(); obj.endOrbitNodeDrag(); end
            obj.FlightGroup.Visible = obj.onOff(~inOrbit);
            obj.OrbitGroup.Visible = obj.onOff(inOrbit);
            obj.ManeuverGroup.Visible = obj.onOff(inOrbit && ~isempty(obj.ManeuverPlan));
            if inOrbit
                obj.FlightGlobe.Visible = 'off';
                obj.Ground.Visible = 'off';
                obj.updateOrbit(snapshot);
            else
                obj.updateFlight(snapshot);
            end
        end

        function orbitCamera(obj,azDelta,elDelta)
            obj.CameraAdjusted = true;
            obj.Azimuth = mod(obj.Azimuth+azDelta,360);
            bounds = obj.elevationBounds();
            current = min(bounds(2),max(bounds(1),obj.Elevation));
            obj.Elevation = min(bounds(2),max(bounds(1),current+elDelta));
            if obj.ViewMode=="flight" && ~isempty(obj.FlightCamera)
                frame=obj.FlightCamera;
                [direction,up]=obj.cameraFrame();
                position=frame.Target+frame.Distance*direction;
                skyPosition=position/obj.LastSnapshot.World.Radius;
                % A compressed vertex at range r is drawn at r/(1+r/L).
                % Moving the camera by d changes its ray by at most twice
                % d/L when d is less than half the range. Use exact mesh
                % reprojection if the displacement could be visible.
                displacement=norm(skyPosition-frame.SkyOrigin);
                pixels=getpixelposition(obj.Axes);
                tolerance=.1*tand(20)/max(1,pixels(4));
                if isinf(frame.Compression) || ...
                        (2*displacement<frame.NearRange && 2*displacement/frame.Compression<tolerance)
                    obj.setSkyCamera(skyPosition,direction,up);
                    obj.setCamera(position,frame.Target,up,40);
                    return;
                end
            end
            obj.refresh();
        end

        function dragCamera(obj,dx,dy)
            % UIFigure mouse Y increases upward. Orbit the camera opposite
            % the drag so visible surface features follow the grabbed point.
            obj.orbitCamera(-.35*dx,-.3*dy);
        end

        function zoom(obj,factor)
            if ~isscalar(factor) || ~isfinite(factor) || factor <= 0, return; end
            obj.CameraAdjusted = true;
            if obj.ViewMode=="orbit" && obj.MapReady
                % Scale travel above the focus-specific near stop. This is
                % reversible and gives fine wheel steps near the surface.
                eyeDistance=norm(obj.Axes.CameraPosition-obj.Axes.CameraTarget);
                origin=.88*obj.MapNearDistance;
                obj.MapDistance=origin+(max(eyeDistance,obj.MapNearDistance)-origin)*factor;
                obj.updateOrbitCamera(obj.LastSnapshot);
                return;
            end
            obj.ZoomFactor = min(8,max(.3,obj.ZoomFactor*factor));
            obj.refresh();
        end

        function setEncounter(obj,result)
            obj.Encounter.setEncounter(result);
        end

        function setManeuver(obj,plan)
            % Preview data are SI inertial coordinates from the planner.
            % Preview propagation is independent of the physical flight.
            obj.finishManeuverDraft();
            obj.ManeuverPlan = plan;
            obj.QueueMode=false;
            obj.ExecutionPlan=plan;
            obj.QueuePlans={}; obj.QueueForecasts={}; obj.SelectedQueueIndex=0; obj.Route=[];
            if ~isempty(plan)
                obj.QueuePlans={plan}; obj.QueueForecasts={plan}; obj.SelectedQueueIndex=1;
            end
            obj.GeometryOnlyManeuver=~isempty(plan) && ~all(isfield(plan, ...
                {'Epoch','SourceEpoch','SourceStage','DeltaVelocity'}));
            obj.PlannedSource=[]; obj.PlannedPrediction=[];
            if isempty(plan)
                resetFocus = obj.MapFocus == "maneuver";
                if resetFocus, obj.MapFocus = "planet"; obj.MapDistance=NaN; end
                obj.endManeuverDrag();
                obj.endOrbitNodeDrag();
                obj.ManeuverExpanded=true;
                obj.ManeuverGroup.Visible = 'off';
                for handle = [obj.ManeuverPath obj.ManeuverCoast ...
                        obj.ManeuverNode obj.ManeuverDirection obj.ManeuverHandles(:)']
                    hidden = nan(size(handle.XData));
                    set(handle,'XData',hidden,'YData',hidden,'ZData',hidden);
                end
                if resetFocus && obj.ViewMode == "orbit", obj.refresh(); end
            end
            obj.syncQueueMarkers();
        end

        function setExecutionManeuver(obj,plan)
            % The session supplies only the still-undelivered impulse.
            obj.ExecutionPlan=plan;
            obj.QueueForecasts={};
            if ~isempty(plan), obj.QueueForecasts={plan}; end
        end

        function setManeuverQueue(obj,plans,selected,forecasts)
            plan=[];
            if selected>=1 && selected<=numel(plans), plan=plans{selected}; end
            if isempty(plan) && ~isempty(obj.ManeuverPlan), obj.setManeuver([]); end
            obj.finishManeuverDraft();
            obj.ManeuverPlan=plan;
            obj.QueueMode=true;
            obj.GeometryOnlyManeuver=false;
            obj.QueuePlans=plans; obj.SelectedQueueIndex=selected;
            if isstruct(forecasts), forecasts=num2cell(forecasts); end
            obj.QueueForecasts=forecasts;
            obj.ExecutionPlan=[];
            if ~isempty(forecasts), obj.ExecutionPlan=forecasts{1}; end
            obj.ManeuverNode.UserData=struct('Kind',"maneuver-node",'NodeIndex',selected);
            obj.syncQueueMarkers();
        end

        function index=maneuverIndexForObject(~,handle)
            index=0;
            if ~isgraphics(handle) || ~isprop(handle,'UserData'), return; end
            data=handle.UserData;
            if isstruct(data) && isfield(data,'NodeIndex'), index=data.NodeIndex; end
        end

        function pending=needsRefresh(obj)
            ready=isempty(obj.ForecastClock) || toc(obj.ForecastClock)>=obj.ForecastRefreshSeconds;
            pending=obj.ViewMode=="orbit" && ...
                ((obj.ForecastPending && ~obj.ForecastInFlight && ready) || ...
                (isempty(obj.ForecastScheduler) && obj.LiveEncounters.readyToRefresh()));
        end

        function status=forecastStatus(obj)
            ready=obj.MapReady && ~obj.ManeuverDraft;
            if ~isempty(obj.ForecastScheduler)
                ready=ready && obj.ForecastHasResult && obj.ForecastPickEnabled && ...
                    obj.MapPredictionRevision==obj.PredictionRevision;
            end
            status=struct('Ready',ready,'Pending',obj.ForecastPending, ...
                'InFlight',obj.ForecastInFlight,'Token',obj.ForecastToken, ...
                'Revision',obj.PredictionRevision,'LastError',obj.ForecastError);
        end

        function setForecastScheduler(obj,scheduler)
            % App Designer owns task lifetime; standalone renderers can keep
            % the synchronous path by leaving this callback empty.
            if ~isempty(scheduler) && ~isa(scheduler,'function_handle')
                error('msp:InvalidForecastScheduler','Forecast scheduler must be a function handle.');
            end
            obj.ForecastScheduler=scheduler; obj.ForecastInFlight=false; obj.ForecastHasResult=false;
            obj.ForecastError="";
            obj.ForecastToken=obj.ForecastToken+1; obj.ForecastClock=[];
            obj.ForecastPending=~isempty(scheduler); obj.ForecastPickEnabled=isempty(scheduler);
        end

        function accepted=acceptForecast(obj,result,failure,cancelled)
            if nargin<3, failure=[]; end
            if nargin<4, cancelled=false; end
            accepted=false;
            if isempty(obj.ForecastScheduler), return; end
            if ~isempty(result) && isfield(result,'Token') && result.Token~=obj.ForecastToken, return; end
            obj.ForecastInFlight=false;
            if cancelled || ~isempty(failure) || isempty(result)
                if ~isempty(failure), obj.ForecastError=string(failure.message); end
                obj.ForecastPending=true; return;
            end
            if obj.ForecastRequestIsDraft
                if ~obj.ManeuverDraft || isempty(obj.LastSnapshot) || ...
                        ~isequaln(result.World,obj.LastSnapshot.World) || ...
                        result.Source.Stage~=obj.LastSnapshot.State.stage || ...
                        result.Source.Phase~=string(obj.LastSnapshot.State.phase) || ...
                        result.Source.Time~=obj.LastSnapshot.State.t || ...
                        norm(result.Source.Position-obj.LastSnapshot.State.r(:))>.01 || ...
                        norm(result.Source.Velocity-obj.LastSnapshot.State.v(:))>.001
                    obj.ForecastPending=true; return;
                end
                % The pointer keeps ownership of the freshest handle, node
                % position and component values. Only background geometry
                % may lag by one completed request within this gesture.
                obj.PlannedPrediction=result.PlannedPrediction;
                obj.PlannedCoast=result.PlannedCoast;
                obj.DraftRenderedKey=result.NodeKey;
                obj.LiveEncounters.acceptForecast(result.Snapshot,result.ActualTrace,result.PlannedTrace, ...
                    result.ActualEncounters,result.PlannedEncounters);
                obj.LiveEncounters.setPickEnabled(false);
                obj.MapEncounterPoints=obj.LiveEncounters.updateCached(obj.LastSnapshot,false);
                obj.updateManeuver(obj.LastSnapshot.World.Radius);
                obj.updateOrbitCamera(obj.LastSnapshot);
                obj.ForecastPickEnabled=false; obj.ForecastError="";
                obj.ForecastPending=~isequaln(obj.DraftRenderedKey,msp.MapForecast.nodeKey(obj.draftForecasts()));
                accepted=true; return;
            end
            currentKey=msp.MapForecast.nodeKey(obj.QueueForecasts);
            sameNodes=isequaln(result.NodeKey,currentKey);
            if ~obj.ManeuverEditable
                % Read-only automatic burns continuously reduce the pending
                % impulse. Show the last completed forecast while computing
                % the next one, but never enable editing of this older path.
                sameNodes=sameNodes || msp.MapForecast.sameNodeIdentity(result.NodeKey,currentKey);
            end
            if isempty(obj.LastSnapshot) || obj.ManeuverDraft || ...
                    ~isequaln(result.World,obj.LastSnapshot.World) || ...
                    result.Source.Stage~=obj.LastSnapshot.State.stage || ...
                    result.Source.Phase~=string(obj.LastSnapshot.State.phase) || ...
                    result.Source.Time>obj.LastSnapshot.State.t || ...
                    ~sameNodes
                obj.ForecastPending=true; return;
            end
            % Publish all paths, bounds and local encounter arcs from one
            % completed immutable forecast; never mix route generations.
            obj.Prediction=result.Prediction; obj.PredictionWorld=result.World;
            obj.PredictionSource=result.Source; obj.ForecastNodes=result.NodeKey;
            obj.PredictionRevision=obj.PredictionRevision+1; obj.PredictionClock=tic;
            obj.Route=result.Route; obj.PlannedPrediction=result.PlannedPrediction;
            obj.PlannedCoast=result.PlannedCoast; obj.PlannedSource=result.PlannedSource;
            obj.LiveEncounters.acceptForecast(result.Snapshot,result.ActualTrace,result.PlannedTrace, ...
                result.ActualEncounters,result.PlannedEncounters);
            obj.ForecastPending=false; obj.ForecastHasResult=true; obj.ForecastError="";
            % Completion runs between UI frames. Disable old graphical
            % metadata until updateOrbit paints this newly accepted result.
            obj.ForecastPickEnabled=false;
            obj.PredictedOrbit.HitTest='off'; obj.PredictedOrbit.PickableParts='none';
            obj.ManeuverPath.HitTest='off'; obj.ManeuverPath.PickableParts='none';
            obj.LiveEncounters.setPickEnabled(false);
            accepted=true;
        end

        function setManeuverEditable(obj,editable)
            obj.ManeuverEditable=logical(editable);
            visible=obj.onOff(obj.ManeuverExpanded && obj.ManeuverEditable);
            set(obj.ManeuverHandles,'Visible',visible);
            obj.ManeuverDirection.Visible=visible;
            if ~obj.ManeuverEditable, obj.endManeuverDrag(); obj.endOrbitNodeDrag(); end
        end

        function updateManeuverDraft(obj,plan)
            % Mouse feedback is immediate; only forecast work is throttled.
            if isempty(plan) || isempty(obj.LastSnapshot), return; end
            if ~obj.ManeuverDraft
                obj.ForecastToken=obj.ForecastToken+1;
                obj.ForecastInFlight=false; obj.ForecastClock=[];
                obj.DraftRenderedKey={};
            end
            obj.ManeuverPlan=plan; obj.ManeuverDraft=true;
            obj.ForecastPickEnabled=false;
            obj.PredictedOrbit.HitTest='off'; obj.PredictedOrbit.PickableParts='none';
            obj.ManeuverPath.HitTest='off'; obj.ManeuverPath.PickableParts='none';
            obj.LiveEncounters.setPickEnabled(false);
            obj.updateManeuver(obj.LastSnapshot.World.Radius);
            if obj.ViewMode=="orbit", obj.updateOrbitCamera(obj.LastSnapshot); end
            obj.refreshDraft();
        end

        function refreshDraft(obj)
            if ~obj.ManeuverDraft || isempty(obj.ForecastScheduler) || ...
                    isempty(obj.LastSnapshot) || obj.GeometryOnlyManeuver
                return;
            end
            obj.ForecastPending=~isequaln(obj.DraftRenderedKey,msp.MapForecast.nodeKey(obj.draftForecasts()));
            obj.requestForecast(obj.LastSnapshot);
        end

        function setManeuverExpanded(obj,expanded)
            obj.ManeuverExpanded=logical(expanded);
            visible=obj.onOff(obj.ManeuverExpanded && obj.ManeuverEditable);
            set(obj.ManeuverHandles,'Visible',visible);
            obj.ManeuverDirection.Visible=visible;
            if ~obj.ManeuverExpanded, obj.endManeuverDrag(); end
        end

        function result=isManeuverNode(obj,hitObject,mousePoint)
            if obj.ViewMode=="orbit" && any(obj.QueueMarkers==hitObject)
                result=true; return;
            end
            result=obj.ViewMode=="orbit" && ~isempty(obj.ManeuverPlan) && ...
                isscalar(hitObject) && isgraphics(hitObject) && isequal(hitObject,obj.ManeuverNode);
            if result || nargin<3 || obj.ViewMode~="orbit" || isempty(obj.ManeuverPlan) || ...
                    ~isscalar(hitObject) || ~isgraphics(hitObject) || numel(mousePoint)~=2 || ...
                    any(~isfinite(mousePoint(:))) || isempty(obj.LastSnapshot)
                return;
            end
            % Near-end-on shafts can overlap the diamond even though their
            % origins start outside it. Reserve a small screen-space centre
            % for selecting/retiming the node before testing any axis handle.
            eligible=isequal(hitObject,obj.PredictedOrbit) || isequal(hitObject,obj.CraftMarker);
            for k=1:numel(obj.ManeuverHandles)
                eligible=eligible || isequal(hitObject,obj.ManeuverHandles(k));
            end
            if ~eligible, return; end
            camera=struct('Position',obj.Axes.CameraPosition,'Target',obj.Axes.CameraTarget, ...
                'UpVector',obj.Axes.CameraUpVector,'ViewAngle',obj.Axes.CameraViewAngle);
            [pixel,depth]=msp.OrbitPicking.project(obj.nodePosition(obj.SelectedQueueIndex,obj.ManeuverPlan)/obj.LastSnapshot.World.Radius, ...
                camera,getpixelposition(obj.Axes,true));
            result=depth>0 && norm(pixel-mousePoint(:))<=9;
        end

        function result=isSpacecraft(obj,hitObject,mousePoint)
            result=false;
            if obj.ViewMode~="orbit" || ~isscalar(hitObject) || ~isgraphics(hitObject)
                return;
            end
            if isequal(hitObject,obj.CraftMarker), result=true; return; end
            if nargin<3 || numel(mousePoint)~=2 || any(~isfinite(mousePoint(:)))
                return;
            end
            % The current orbit or a node can win the native depth hit at
            % the craft marker. Reserve its small screen area for focus,
            % without selecting a vessel through a foreground body.
            eligible=isequal(hitObject,obj.PredictedOrbit) || isequal(hitObject,obj.ManeuverNode) || ...
                isequal(hitObject,obj.ManeuverPath) || any(obj.QueueMarkers==hitObject);
            if isprop(hitObject,'UserData')
                data=hitObject.UserData;
                eligible=eligible || (isstruct(data) && isscalar(data) && ...
                    isfield(data,'Kind') && data.Kind=="encounter-route");
            end
            for k=1:numel(obj.ManeuverHandles)
                eligible=eligible || isequal(hitObject,obj.ManeuverHandles(k));
            end
            if ~eligible, return; end
            camera=struct('Position',obj.Axes.CameraPosition,'Target',obj.Axes.CameraTarget, ...
                'UpVector',obj.Axes.CameraUpVector,'ViewAngle',obj.Axes.CameraViewAngle);
            position=[obj.CraftMarker.XData;obj.CraftMarker.YData;obj.CraftMarker.ZData];
            [pixel,depth]=msp.OrbitPicking.project(position,camera,getpixelposition(obj.Axes,true));
            result=isscalar(depth) && depth>0 && norm(pixel-mousePoint(:))<=9;
        end

        function id=bodyIdForObject(obj,hitObject)
            id="";
            if obj.ViewMode~="orbit", return; end
            while isscalar(hitObject) && isgraphics(hitObject) && ~isequal(hitObject,obj.Axes)
                if isprop(hitObject,'UserData')
                    data=hitObject.UserData;
                    if isstruct(data) && isscalar(data) && isfield(data,'Kind') && ...
                            string(data.Kind)=="celestial-body" && isfield(data,'BodyId')
                        id=string(data.BodyId); return;
                    end
                end
                hitObject=hitObject.Parent;
            end
        end

        function [epoch,position,hit,distance]=pickOrbit(obj,mousePoint,maxPixels)
            if nargin<3, maxPixels=12; end
            epoch=nan; position=nan(3,1); hit=false; distance=inf;
            if obj.ViewMode~="orbit" || isempty(obj.LastSnapshot), return; end
            capture=obj.OrbitNodeDragCapture;
            if isempty(capture)
                if ~obj.ForecastPickEnabled, return; end
                capture=obj.orbitPickCapture();
            end
            if isempty(capture), return; end
            [epoch,point,hit,distance]=msp.OrbitPicking.pick(capture.Points,capture.Times, ...
                mousePoint,capture.Camera,capture.Viewport,capture.MinEpoch,maxPixels);
            if hit && epoch>=capture.MaxEpoch, hit=false; end
            if hit, position=point*capture.Scale; end
        end

        function [epoch,hit,routeIndex]=pickRoute(obj,mousePoint,hitObject)
            epoch=NaN; hit=false; routeIndex=0;
            if obj.ViewMode~="orbit" || isempty(obj.LastSnapshot), return; end
            if isequal(hitObject,obj.OrbitTrail) || obj.ManeuverDraft || ~obj.ManeuverEditable || ~obj.ForecastPickEnabled, return; end
            camera=struct('Position',obj.Axes.CameraPosition,'Target',obj.Axes.CameraTarget, ...
                'UpVector',obj.Axes.CameraUpVector,'ViewAngle',obj.Axes.CameraViewAngle);
            viewport=getpixelposition(obj.Axes,true); now=obj.LastSnapshot.State.t;
            if isgraphics(hitObject) && isprop(hitObject,'UserData')
                data=hitObject.UserData;
                if isstruct(data) && isfield(data,'Kind') && data.Kind=="encounter-route"
                    if ~strcmp(hitObject.HitTest,'on') || strcmp(hitObject.PickableParts,'none'), return; end
                    points=[hitObject.XData;hitObject.YData;hitObject.ZData];
                    [epoch,hit]=obj.pickBounded(points,data.Times,mousePoint,camera,viewport, ...
                        max(now+.01,data.MinEpoch+.01),data.MaxEpoch-.01);
                    routeIndex=data.RouteIndex; return;
                end
            end
            best=Inf; limit=Inf;
            if ~isempty(obj.Route), limit=obj.Route.CoastMaxEpoch; end
            if ~isequal(hitObject,obj.ManeuverPath)
                data=obj.PredictedOrbit.UserData;
                if isstruct(data) && isfield(data,'Times')
                    points=[obj.PredictedOrbit.XData;obj.PredictedOrbit.YData;obj.PredictedOrbit.ZData];
                    [epoch,hit,best]=obj.pickBounded(points,data.Times,mousePoint,camera,viewport,now+.01,limit-.01);
                end
            end
            % A hit on the unburned path cannot select its now-invalid tail.
            if isequal(hitObject,obj.PredictedOrbit), return; end
            if ~isempty(obj.Route)
                for segment=obj.Route.Segments
                    trace=segment.Trace;
                    [candidate,found,distance]=obj.pickBounded(trace.Positions/obj.LastSnapshot.World.Radius, ...
                        trace.Times,mousePoint,camera,viewport,max(now+.01,trace.PickMinEpoch+.01),trace.PickMaxEpoch-.01);
                    if found && distance<best
                        epoch=candidate; hit=true; best=distance; routeIndex=segment.RouteIndex;
                    end
                end
            end
            if ~isequal(hitObject,obj.ManeuverPath)
                [candidate,found,index,distance]=obj.LiveEncounters.pickRoute(mousePoint,camera,viewport,now);
                if found && (distance<best || (abs(distance-best)<1e-9 && candidate<epoch))
                    epoch=candidate; hit=true; routeIndex=index;
                end
            end
        end

        function started=beginOrbitNodeDrag(obj)
            started=false;
            if obj.ViewMode~="orbit" || ~obj.ManeuverEditable || ~obj.ForecastPickEnabled || isempty(obj.ManeuverPlan), return; end
            obj.endManeuverDrag();
            capture=obj.orbitPickCapture();
            if isempty(capture) || numel(capture.Times)<2, return; end
            obj.OrbitNodeDragCapture=capture;
            obj.invalidateGestureForecast();
            started=true;
        end

        function endOrbitNodeDrag(obj)
            obj.OrbitNodeDragCapture=[];
        end

        function setMapFocus(obj,focus)
            focus = string(focus);
            if ~isscalar(focus) || (~ismember(focus,["planet","craft","maneuver","system"]) && ...
                    ~startsWith(focus,"body:"))
                error('msp:InvalidMapFocus','Unknown map focus.');
            end
            obj.endManeuverDrag();
            obj.endOrbitNodeDrag();
            if focus == "maneuver" && isempty(obj.ManeuverPlan), focus = "planet"; end
            if startsWith(focus,"body:")
                [~,~,found]=obj.Celestials.bodyFocus(extractAfter(focus,"body:"));
                if ~found, focus="planet"; end
            end
            obj.MapDistance=NaN;
            obj.MapFocus = focus;
            obj.CameraAdjusted = true;
            if obj.ViewMode == "orbit", obj.refresh(); end
        end

        function started = beginManeuverDrag(obj,hitObject,mousePoint)
            started = false;
            if obj.ViewMode ~= "orbit" || ~obj.ManeuverEditable || ~obj.ManeuverExpanded || isempty(obj.ManeuverPlan) || ...
                    isempty(obj.LastSnapshot) || ~isscalar(hitObject) || ~isgraphics(hitObject)
                return;
            end
            index = [];
            for k = 1:numel(obj.ManeuverHandles)
                if isequal(hitObject,obj.ManeuverHandles(k)), index = k; break; end
            end
            if isempty(index), return; end
            obj.endOrbitNodeDrag();
            obj.endManeuverDrag();
            data = obj.ManeuverHandles(index).UserData;
            plan = obj.ManeuverPlan; world = obj.LastSnapshot.World;
            plan.Position=obj.nodePosition(obj.SelectedQueueIndex,plan);
            camera=struct('Position',obj.Axes.CameraPosition,'Target',obj.Axes.CameraTarget, ...
                'UpVector',obj.Axes.CameraUpVector,'ViewAngle',obj.Axes.CameraViewAngle);
            viewport=getpixelposition(obj.Axes,true);
            [rayOrigin,rayDirection]=msp.OrbitPicking.ray(mousePoint,camera,viewport);
            if any(~isfinite([rayOrigin;rayDirection])), return; end
            scale = max(50,.3*sqrt(world.Mu/norm(plan.Position)));
            capture = msp.ManeuverDrag.begin(plan.Position/world.Radius, ...
                data.Sign*plan.Basis(:,data.Component),data.Component,data.Sign, ...
                plan.Components,rayOrigin,rayDirection,mousePoint,scale);
            if isempty(capture), return; end
            capture.ComponentLimit=msp.ManeuverPlanner.componentLimit(world);
            capture.Camera=camera; capture.Viewport=viewport;
            obj.ManeuverDragCapture = capture;
            obj.invalidateGestureForecast();
            obj.ManeuverDragLimits = [obj.Axes.XLim;obj.Axes.YLim;obj.Axes.ZLim];
            obj.ManeuverDragCameraPosition = obj.Axes.CameraPosition;
            obj.ManeuverDragCameraTarget = obj.Axes.CameraTarget;
            handle = obj.ManeuverHandles(index);
            tip = [handle.XData(2);handle.YData(2);handle.ZData(2)];
            obj.ManeuverDragHandle = index;
            obj.ManeuverDragBaseLength = norm(tip-plan.Position(:)/world.Radius);
            obj.ManeuverDragDisplayLength = obj.ManeuverDragBaseLength;
            obj.ManeuverDragStyle = struct('Color',handle.Color, ...
                'LineWidth',handle.LineWidth,'MarkerSize',handle.MarkerSize, ...
                'MarkerFaceColor',handle.MarkerFaceColor,'MarkerEdgeColor',handle.MarkerEdgeColor);
            highlight = handle.Color+.45*(1-handle.Color);
            set(handle,'Color',highlight,'MarkerFaceColor',highlight,'MarkerEdgeColor',highlight, ...
                'LineWidth',handle.LineWidth+1.5,'MarkerSize',handle.MarkerSize+3);
            started = true;
        end

        function components = dragManeuver(obj,mousePoint)
            components = [];
            if isempty(obj.ManeuverDragCapture) || obj.ViewMode ~= "orbit", return; end
            capture=obj.ManeuverDragCapture;
            [rayOrigin,rayDirection]=msp.OrbitPicking.ray(mousePoint,capture.Camera,capture.Viewport);
            if any(~isfinite([rayOrigin;rayDirection])), return; end
            components = msp.ManeuverDrag.update(capture,rayOrigin,rayDirection,mousePoint);
            if ~isempty(components)
                capture = obj.ManeuverDragCapture;
                offset = capture.Sign*(components(capture.Component)- ...
                    capture.Components(capture.Component))/capture.Scale;
                base = obj.ManeuverDragBaseLength;
                obj.ManeuverDragDisplayLength = max(.25*base,min(3*base,base+offset));
                obj.updateManeuverHandles(obj.LastSnapshot.World.Radius);
            end
        end

        function endManeuverDrag(obj)
            handleIndex = obj.ManeuverDragHandle;
            style = obj.ManeuverDragStyle;
            obj.ManeuverDragCapture = [];
            obj.ManeuverDragLimits = [];
            obj.ManeuverDragCameraPosition = [];
            obj.ManeuverDragCameraTarget = [];
            obj.ManeuverDragHandle = [];
            obj.ManeuverDragBaseLength = [];
            obj.ManeuverDragDisplayLength = [];
            obj.ManeuverDragStyle = [];
            if ~isempty(handleIndex) && isgraphics(obj.ManeuverHandles(handleIndex))
                set(obj.ManeuverHandles(handleIndex),'Color',style.Color, ...
                    'MarkerFaceColor',style.MarkerFaceColor,'MarkerEdgeColor',style.MarkerEdgeColor, ...
                    'LineWidth',style.LineWidth,'MarkerSize',style.MarkerSize);
                if obj.ViewMode == "orbit" && ~isempty(obj.ManeuverPlan) && ~isempty(obj.LastSnapshot)
                    obj.updateManeuverHandles(obj.LastSnapshot.World.Radius);
                end
            end
        end

        function rackModel(obj,ax,id,hasDesign)
            if nargin<4, hasDesign=false; end
            holder=hgtransform('Parent',ax);
            obj.drawAxialPart(holder,id,0,true,false);
            if ~hasDesign
                axis(ax,'equal'); view(ax,32,17); axis(ax,'off');
                ax.Tag='msp-rack-model';
            end
            if strcmp(ax.XTickMode,'auto') || strcmp(ax.YTickMode,'auto') || strcmp(ax.ZTickMode,'auto')
                ax.XTick=[]; ax.YTick=[]; ax.ZTick=[];
            end
            axis(ax,'tight');
            % At thumbnail size, axes padding and a hidden toolbar can
            % occupy nearly the entire height of the part's viewport.
            ax.Padding='tight';
            if ~isempty(ax.Toolbar), ax.Toolbar=[]; end
            disableDefaultInteractivity(ax);
            camlight(ax,'headlight'); ax.UserData=id;
        end

        function moveBranch(obj,index,delta)
            if isempty(obj.StackGroup) || ~isgraphics(obj.StackGroup), return; end
            ax=obj.Axes; forward=ax.CameraTarget(:)-ax.CameraPosition(:);
            right=cross(forward,ax.CameraUpVector(:)); right=right/norm(right);
            up=cross(right,forward); up=up/norm(up);
            box=getpixelposition(ax,true);
            d=(right*delta(1)+up*delta(2))*2*norm(forward)*tand(ax.CameraViewAngle/2)/box(4);
            m=eye(4); rot=obj.RocketGroup.Matrix(1:3,1:3); m(1:3,4)=rot'*d;
            for part=reshape(obj.StackGroup.Children,1,[])
                if isappdata(part,'AxialIndex') && getappdata(part,'AxialIndex')>=index
                    part.Matrix=m;
                end
            end
        end

        function slot=snapInterface(obj,point,lastSlot)
            slot=0;
            if isempty(obj.StackSocket) || ~isgraphics(obj.StackSocket), return; end
            obj.StackSocket.Visible='off';
            if isempty(point) || ~isstring(obj.AssemblyParts), return; end
            box=getpixelposition(obj.Axes,true); pt=point(:);
            if any(pt<box(1:2)') || any(pt>(box(1:2)+box(3:4))'), return; end
            heights=[obj.StackBase(end),obj.StackBase(1:end-1)];
            if nargin>=3, heights=heights(1:min(end,lastSlot)); end
            xyz=obj.RocketGroup.Matrix*[zeros(2,numel(heights));heights;ones(size(heights))];
            eyePos=obj.Axes.CameraPosition(:);
            forward=obj.Axes.CameraTarget(:)-eyePos; forward=forward/norm(forward);
            right=cross(forward,obj.Axes.CameraUpVector(:)); right=right/norm(right);
            up=cross(right,forward); delta=xyz(1:3,:)-eyePos;
            depth=forward'*delta;
            scale=box(4)/(2*tand(obj.Axes.CameraViewAngle/2));
            pix=box(1:2)'+box(3:4)'/2+scale*[right';up']*delta./depth;
            dist=vecnorm(pix-pt); dist(depth<=0)=Inf;
            [nearest,index]=min(dist);
            if isempty(nearest) || nearest>58, return; end
            slot=index; theta=linspace(0,2*pi,49);
            set(obj.StackSocket,'XData',2.65*cos(theta),'YData',2.65*sin(theta), ...
                'ZData',heights(index)*ones(size(theta)),'Visible','on');
        end

        function setAssemblyDraft(obj,parts,index)
            obj.AssemblyParts=parts; obj.AssemblyIndex=index;
        end

        function reset(obj)
            % Call before updating a newly loaded/reset world or scenario.
            % Time alone cannot distinguish two different saves at the same t.
            obj.History = zeros(3,0); obj.HistoryTimes=zeros(1,0); obj.LastTime = -inf;
            obj.LaunchDirection = [];
            obj.LaunchPadEnabled = false;
            obj.LandingGridFixed=[]; obj.LandingGridAnchor=[];
            obj.GroundSampleKey={}; obj.GroundPoints=[];
            obj.LastSnapshot = []; obj.MapDistance=NaN; obj.MapReady=false; obj.FlightCamera=[];
            obj.MapTrajectory=zeros(3,0); obj.MapEncounterPoints=zeros(3,0);
            obj.ForecastPending=~isempty(obj.ForecastScheduler); obj.ManeuverDraft=false;
            obj.ForecastInFlight=false; obj.ForecastToken=obj.ForecastToken+1;
            obj.ForecastClock=[]; obj.ForecastNodes={}; obj.ForecastHasResult=false; obj.ForecastError="";
            obj.ForecastPickEnabled=isempty(obj.ForecastScheduler);
            obj.Azimuth = -55; obj.Elevation = 8; obj.ZoomFactor = 1;
            obj.CameraAdjusted = false; obj.SpaceFramed = false;
            obj.MapFocus = "planet";
            obj.Prediction=[]; obj.PredictionWorld=[]; obj.PredictionSource=[];
            obj.PredictionClock=[];
            obj.setManeuver([]);
            obj.Encounter.setEncounter([]);
            obj.LiveEncounters.reset(); obj.HistoryTrail.reset();
            for handle = obj.PredictedOrbit
                if isgraphics(handle)
                    set(handle,'XData',nan,'YData',nan,'ZData',nan);
                end
            end
        end

        function delete(obj)
            if ~isempty(obj.MapCompanions), delete(obj.MapCompanions); end
            if ~isempty(obj.LiveEncounters) && isvalid(obj.LiveEncounters), delete(obj.LiveEncounters); end
            if ~isempty(obj.Celestials) && isvalid(obj.Celestials), delete(obj.Celestials); end
            if obj.DesignAxes
                for ax=[obj.Axes,obj.BackgroundAxes]
                    if isgraphics(ax), cla(ax); end
                end
                return
            end
            if ~isempty(obj.BackgroundAxes) && isgraphics(obj.BackgroundAxes)
                delete(obj.BackgroundAxes);
            end
            if ~isempty(obj.ViewHost) && isgraphics(obj.ViewHost)
                parent=obj.ViewHost.Parent;
                if isgraphics(obj.Axes) && isgraphics(parent) && strcmp(parent.BeingDeleted,'off')
                    obj.Axes.Parent=parent;
                    msp.SceneRenderer.matchPlacement(obj.Axes,obj.ViewHost);
                end
                delete(obj.ViewHost);
            end
        end
    end

    methods (Static)
        function scene=fromDesign(foreground,background,flightOnly)
            % The app owns both layers across flight changes and renderer resets.
            scene=msp.SceneRenderer(foreground,flightOnly,background,true);
        end

        function [scene,foreground]=layered(background,flightOnly)
            % Create both native layers in their final parent and paint order.
            % The app's original placeholder becomes its background layer.
            if nargin<2, flightOnly=false; end
            cla(background);
            foreground=uiaxes(background.Parent,'Tag',background.Tag);
            msp.SceneRenderer.matchPlacement(foreground,background);
            scene=msp.SceneRenderer(foreground,flightOnly,background);
        end
    end

    methods (Access = private)
        function invalidateGestureForecast(obj)
            % A task started before this pointer gesture must not publish
            % during capture, even before the first mouse-motion event.
            if isempty(obj.ForecastScheduler), return; end
            obj.ForecastToken=obj.ForecastToken+1; obj.ForecastInFlight=false;
            obj.ForecastClock=[]; obj.ForecastPickEnabled=false;
            obj.PredictedOrbit.HitTest='off'; obj.PredictedOrbit.PickableParts='none';
            obj.ManeuverPath.HitTest='off'; obj.ManeuverPath.PickableParts='none';
            obj.LiveEncounters.setPickEnabled(false);
        end

        function finishManeuverDraft(obj)
            if ~obj.ManeuverDraft, return; end
            obj.ManeuverDraft=false; obj.DraftRenderedKey={};
            obj.ForecastToken=obj.ForecastToken+1; obj.ForecastInFlight=false;
            obj.ForecastRequestIsDraft=false; obj.ForecastClock=[];
            obj.ForecastHasResult=false; obj.ForecastPending=~isempty(obj.ForecastScheduler);
            obj.ForecastPickEnabled=isempty(obj.ForecastScheduler); obj.PlannedSource=[];
        end

        function nodes=draftForecasts(obj)
            nodes=obj.QueueForecasts; selected=0;
            for k=1:numel(nodes)
                index=k;
                if isfield(nodes{k},'QueueIndex'), index=nodes{k}.QueueIndex; end
                if index==obj.SelectedQueueIndex, selected=k; break; end
            end
            if selected==0, return; end
            old=nodes{selected}; node=obj.ManeuverPlan;
            if isfield(old,'QueueIndex'), node.QueueIndex=old.QueueIndex; end
            node.EffectiveEpoch=node.Epoch; node.OriginalEpoch=node.Epoch;
            nodes{selected}=node;
            for k=selected:numel(nodes)
                % Resolve these components in the freshly propagated local
                % orbital frame, including all downstream queue nodes.
                nodes{k}.UseLocalComponents=true;
            end
        end

        function position=nodePosition(obj,index,plan)
            position=plan.Position(:);
            if ~obj.ManeuverEditable, return; end
            if obj.QueueMode && ~obj.ManeuverDraft && ~isempty(obj.Route) && ~isempty(obj.Route.Nodes) && ...
                    (isempty(obj.ForecastScheduler) || isequaln(obj.ForecastNodes,msp.MapForecast.nodeKey(obj.QueueForecasts)))
                found=find([obj.Route.Nodes.NodeIndex]==index,1);
                if ~isempty(found), position=obj.Route.Nodes(found).Position; end
            end
        end

        function syncQueueMarkers(obj)
            count=numel(obj.QueuePlans);
            while numel(obj.QueueMarkers)>count
                delete(obj.QueueMarkers(end)); delete(obj.QueueLabels(end));
                obj.QueueMarkers(end)=[]; obj.QueueLabels(end)=[];
            end
            while numel(obj.QueueMarkers)<count
                index=numel(obj.QueueMarkers)+1;
                obj.QueueMarkers(index)=line('Parent',obj.ManeuverGroup,'XData',nan,'YData',nan, ...
                    'ZData',nan,'LineStyle','none','Marker','diamond','MarkerSize',8, ...
                    'Color',obj.Palette.warning,'MarkerFaceColor',obj.Palette.warning, ...
                    'Tag',sprintf('msp-queue-node-%d',index),'HitTest','on','PickableParts','all', ...
                    'UserData',struct('Kind',"maneuver-node",'NodeIndex',index));
                obj.QueueLabels(index)=text('Parent',obj.ManeuverGroup,'Position',[0 0 0], ...
                    'String',string(index),'Color',obj.Palette.warning,'FontSize',11, ...
                    'HitTest','off','PickableParts','none','VerticalAlignment','bottom');
            end
            if isempty(obj.LastSnapshot), return; end
            for index=1:count
                point=obj.nodePosition(index,obj.QueuePlans{index})/obj.LastSnapshot.World.Radius;
                set(obj.QueueMarkers(index),'XData',point(1),'YData',point(2),'ZData',point(3), ...
                    'Visible',obj.onOff(index~=obj.SelectedQueueIndex));
                set(obj.QueueLabels(index),'Position',point','String',"  "+index);
            end
        end

        function capture=orbitPickCapture(obj)
            capture=[]; data=obj.PredictedOrbit.UserData;
            if isempty(obj.LastSnapshot) || ~isstruct(data) || ~isfield(data,'Times'), return; end
            camera=struct('Position',obj.Axes.CameraPosition,'Target',obj.Axes.CameraTarget, ...
                'UpVector',obj.Axes.CameraUpVector,'ViewAngle',obj.Axes.CameraViewAngle);
            capture=struct('Points',[obj.PredictedOrbit.XData;obj.PredictedOrbit.YData;obj.PredictedOrbit.ZData], ...
                'Times',data.Times,'Camera',camera,'Viewport',getpixelposition(obj.Axes,true), ...
                'MinEpoch',obj.LastSnapshot.State.t+1e-3,'Scale',obj.LastSnapshot.World.Radius, ...
                'MaxEpoch',Inf,'Kind',"actual",'Limits',[obj.Axes.XLim;obj.Axes.YLim;obj.Axes.ZLim],'PathData',data);
            if obj.QueueMode && ~isempty(obj.Prediction)
                capture.Points=obj.Prediction.Positions/obj.LastSnapshot.World.Radius;
                capture.Times=obj.Prediction.Times;
                capture.PathData.Times=capture.Times;
            end
            if ~isempty(obj.Route) && obj.SelectedQueueIndex>0
                preceding=find([obj.Route.Segments.NodeIndex]<obj.SelectedQueueIndex,1,'last');
                if ~isempty(preceding)
                    segment=obj.Route.Segments(preceding);
                    curve=obj.predictCurve(obj.LastSnapshot,segment.StartEpoch, ...
                        segment.SourcePosition,segment.SourceVelocity);
                    % Keep the already visible incoming arc exact; append
                    % only its unburned continuation for dragging later.
                    tail=curve.Times>segment.Trace.Times(end);
                    curve.Times=[segment.Trace.Times curve.Times(tail)];
                    curve.Positions=[segment.Trace.Positions curve.Positions(:,tail)];
                    capture.Points=curve.Positions/obj.LastSnapshot.World.Radius;
                    capture.Times=curve.Times;
                    capture.MinEpoch=segment.StartEpoch+.01;
                    capture.Kind="planned";
                end
                if obj.SelectedQueueIndex<numel(obj.QueuePlans)
                    capture.MaxEpoch=obj.QueuePlans{obj.SelectedQueueIndex+1}.Epoch-.01;
                end
            end
        end

        function refresh(obj)
            if isempty(obj.LastSnapshot), return; end
            if obj.ViewMode=="orbit" && obj.MapReady
                obj.updateOrbitCamera(obj.LastSnapshot);
            else
                obj.update(obj.LastSnapshot,obj.ViewMode,obj.CameraMode);
            end
        end

        function buildFlight(obj)
            p = obj.Palette;
            obj.RocketGroup = hgtransform('Parent',obj.FlightGroup,'Tag','msp-rocket-body');
            obj.BoosterGroup = hgtransform('Parent',obj.RocketGroup);
            obj.UpperGroup = hgtransform('Parent',obj.RocketGroup);
            obj.CapsuleGroup = hgtransform('Parent',obj.RocketGroup);
            obj.tube(obj.BoosterGroup,[0 .4 1.3 9.4 10],[.85 1.1 1.25 1.25 1.1],p.white);
            obj.tube(obj.BoosterGroup,[.2 .8],[.8 .56],p.metal);
            obj.tube(obj.BoosterGroup,[2.1 2.7],[1.27 1.27],p.primary);
            obj.tube(obj.BoosterGroup,[8.9 9.4],[1.27 1.27],p.metal);
            for angle = 0:90:270
                vertices = [1.1 0 3.3;3 0 .7;3 0 .15;1.1 0 .2];
                a = deg2rad(angle); rot = [cos(a) -sin(a) 0;sin(a) cos(a) 0;0 0 1];
                patch('Parent',obj.BoosterGroup,'Vertices',vertices*rot', ...
                    'Faces',[1 2 3 4],'FaceColor',p.metal,'EdgeColor','none');
            end
            obj.tube(obj.UpperGroup,[10 10.5 15.8 16.4 17],[1.1 1 1 1 .88],p.white);
            obj.tube(obj.UpperGroup,[10.6 11.1],[1.02 1.02],p.warning);
            obj.tube(obj.UpperGroup,[15.2 15.7],[1.02 1.02],p.metal);
            obj.tube(obj.CapsuleGroup,[17 17.4 18.7 20],[.95 1 .8 .03],p.white);
            obj.tube(obj.CapsuleGroup,[17.4 17.8],[1.01 .95],p.metal);
            % Window strips retain their apparent orientation as the craft rolls.
            obj.tube(obj.CapsuleGroup,[18.3 18.55],[.87 .83],p.primary);
            obj.FlameGroup = hgtransform('Parent',obj.RocketGroup);
            obj.tube(obj.FlameGroup,[-1 -.55 0],[.03 .45 .70],p.warning);
            obj.tube(obj.FlameGroup,[-.68 -.25 0],[.01 .28 .46],[.65 .90 1]);
            obj.ChuteGroup = hgtransform('Parent',obj.FlightGroup,'Visible','off', ...
                'Tag','msp-chute-frame');
            [theta,phi] = meshgrid(linspace(0,2*pi,25),linspace(0,pi/2,9));
            obj.ChuteTheta = theta; obj.ChutePhi = phi;
            colors = zeros([size(theta) 3]);
            for k = 1:3
                colors(:,:,k) = p.warning(k)+(p.white(k)-p.warning(k)).*(mod(floor(theta/(pi/4)),2));
            end
            obj.ChuteCanopy = surface('Parent',obj.ChuteGroup, ...
                'XData',8*sin(phi).*cos(theta),'YData',8*sin(phi).*sin(theta), ...
                'ZData',10+4*cos(phi),'CData',colors,'FaceColor','texturemap', ...
                'EdgeColor','none','Tag','msp-chute-canopy');
            ropes = nan(3,24);
            for k = 1:8
                a = (k-1)*pi/4;
                ropes(:,3*k-2:3*k) = [zeros(3,1),[8*cos(a);8*sin(a);10],nan(3,1)];
            end
            obj.ChuteRopes = line('Parent',obj.ChuteGroup,'XData',ropes(1,:), ...
                'YData',ropes(2,:),'ZData',ropes(3,:),'Color',p.white, ...
                'LineWidth',.6,'Tag','msp-chute-lines');
            obj.Ground = surface('Parent',obj.FlightGroup,'XData',zeros(2), ...
                'YData',zeros(2),'ZData',zeros(2), ...
                'CData',zeros(2,2,3),'FaceColor','interp', ...
                'FaceLighting','gouraud','AmbientStrength',.65, ...
                'DiffuseStrength',.50,'SpecularStrength',0, ...
                'EdgeColor','none','Tag','msp-local-surface');
            obj.PadVertices = [-14 -14 0;14 -14 0;14 14 0;-14 14 0];
            obj.Pad = patch('Parent',obj.FlightGroup,'Vertices',obj.PadVertices, ...
                'Faces',[1 2 3 4],'FaceColor',[.24 .28 .30],'EdgeColor',[.44 .49 .50], ...
                'Tag','msp-launch-pad');
            a = linspace(0,2*pi,65);
            obj.PadMark = line('Parent',obj.FlightGroup,'XData',8*cos(a), ...
                'YData',8*sin(a),'ZData',zeros(size(a))+.03, ...
                'Color',p.warning,'LineWidth',1.2,'Tag','msp-launch-pad-mark');
            obj.ensureLandingGraphics();
        end

        function ensureLandingGraphics(obj)
            % Also initializes graphics on renderer instances that were
            % already alive when the landing module code was loaded.
            p=obj.Palette;
            if isempty(obj.LanderGroup) || ~isgraphics(obj.LanderGroup)
                obj.LanderGroup=hgtransform('Parent',obj.RocketGroup, ...
                    'Visible','off','Tag','msp-lander-body');
                obj.tube(obj.LanderGroup,[10 10.35 11.1],[.65 .42 .36],p.metal);
                obj.tube(obj.LanderGroup,[11 11.35 12.3],[1.05 1.25 1.25],p.warning);
                obj.tube(obj.LanderGroup,[12.25 12.45 13.55 14],[1.27 1.12 .94 .03],p.white);
                obj.tube(obj.LanderGroup,[12.65 13.08],[1.10 1.03],p.primary);
                obj.tube(obj.LanderGroup,[11.35 11.55],[1.27 1.27],p.metal);
                for angle=45:90:315
                    a=deg2rad(angle); radial=[cos(a);sin(a);0];
                    attachment=1.02*radial+[0;0;11.9];
                    knee=1.85*radial+[0;0;10.8]; foot=2.3*radial+[0;0;10.06];
                    obj.landerStrut(attachment,knee,.09,p.white);
                    obj.landerStrut(knee,foot,.085,p.metal);
                    obj.landerStrut(.94*radial+[0;0;11.1],foot,.055,p.warning);
                    theta=linspace(0,2*pi,9);
                    patch('Parent',obj.LanderGroup, ...
                        'XData',foot(1)+.36*cos(theta),'YData',foot(2)+.36*sin(theta), ...
                        'ZData',10.03*ones(size(theta)),'FaceColor',p.metal, ...
                        'EdgeColor',p.white,'LineWidth',.5,'Tag','msp-lander-foot', ...
                        'HitTest','off','PickableParts','none');
                end
            end
            if isempty(obj.FairingGroup) || ~isgraphics(obj.FairingGroup)
                obj.FairingGroup=hgtransform('Parent',obj.RocketGroup, ...
                    'Visible','off','Tag','msp-payload-fairing');
                profile=[10 10.5 13.9 14.6 15.8 16.4];
                radii=[2.75 2.75 2.75 2.3 1.1 .015];
                obj.tube(obj.FairingGroup,profile,radii,p.white);
                obj.tube(obj.FairingGroup,[9.7 10],[1.1 2.75],p.metal);
                obj.tube(obj.FairingGroup,[10.05 10.27],[2.77 2.77],p.warning);
                for side=[-1 1]
                    line('Parent',obj.FairingGroup,'XData',zeros(size(profile)), ...
                        'YData',side*(radii+.015),'ZData',profile,'Color',p.metal, ...
                        'LineWidth',.8,'HitTest','off','PickableParts','none');
                end
            end
            if isempty(obj.LandingCueGroup) || ~isgraphics(obj.LandingCueGroup)
                obj.LandingCueGroup=hgtransform('Parent',obj.FlightGroup, ...
                    'Visible','off','Tag','msp-landing-surface-cues');
                obj.LandingGrid=line('Parent',obj.LandingCueGroup, ...
                    'XData',NaN,'YData',NaN,'ZData',NaN,'Color',[.28 .44 .46], ...
                    'LineWidth',.55,'Tag','msp-landing-ground-grid', ...
                    'HitTest','off','PickableParts','none');
                obj.LandingShadow=patch('Parent',obj.LandingCueGroup, ...
                    'XData',NaN,'YData',NaN,'ZData',NaN,'FaceColor',[.015 .025 .03], ...
                    'EdgeColor','none','FaceAlpha',.25,'Tag','msp-landing-shadow', ...
                    'HitTest','off','PickableParts','none');
                obj.LandingGridFixed=[]; obj.LandingGridAnchor=[];
            end
        end

        function landerStrut(obj,startPoint,endPoint,radius,color)
            axis=(endPoint-startPoint); axis=axis/norm(axis);
            tangent=cross(axis,[0;0;1]);
            if norm(tangent)<.01, tangent=cross(axis,[1;0;0]); end
            tangent=tangent/norm(tangent); normal=cross(axis,tangent);
            a=linspace(0,2*pi,9);
            ring=radius*(tangent*cos(a)+normal*sin(a));
            first=startPoint+ring; last=endPoint+ring;
            surface('Parent',obj.LanderGroup,'XData',[first(1,:);last(1,:)], ...
                'YData',[first(2,:);last(2,:)],'ZData',[first(3,:);last(3,:)], ...
                'FaceColor',color,'EdgeColor','none','FaceLighting','gouraud', ...
                'HitTest','off','PickableParts','none');
        end

        function updateLandingCues(obj,enabled,position,basis,world,epoch,altitude,bodyId)
            obj.LandingCueGroup.Visible=obj.onOff(enabled && altitude<120);
            if ~enabled || altitude>=120, return; end
            rotation=msp.WorldSurface.rotation(world,epoch);
            fixedPosition=rotation'*position;
            % The reference marks stay fixed to the rotating surface. They
            % are rebuilt only after flying beyond their local 100 m patch.
            rebuild=isempty(obj.LandingGridFixed) || obj.LandingGridBody~=bodyId || obj.LandingGridRadius~=world.Radius;
            if ~rebuild, rebuild=norm(fixedPosition/norm(fixedPosition)*world.Radius-obj.LandingGridAnchor)>35; end
            if rebuild
                xy=zeros(3,0); segment=linspace(-50,50,21);
                for value=-50:10:50
                    xy=[xy [segment;value*ones(size(segment));zeros(size(segment))] nan(3,1) ...
                        [value*ones(size(segment));segment;zeros(size(segment))] nan(3,1)]; %#ok<AGROW>
                end
                surface=position/norm(position)*world.Radius+basis*xy;
                surface=surface./vecnorm(surface,2,1)*(world.Radius+.045);
                obj.LandingGridFixed=rotation'*surface;
                obj.LandingGridAnchor=fixedPosition/norm(fixedPosition)*world.Radius;
                obj.LandingGridBody=bodyId;
                obj.LandingGridRadius=world.Radius;
            end
            points=basis'*(rotation*obj.LandingGridFixed-position);
            set(obj.LandingGrid,'XData',points(1,:),'YData',points(2,:),'ZData',points(3,:));
            % A simple contact shadow provides height perception without
            % particles or another physics surface.
            angle=linspace(0,2*pi,33); spread=2.2+.025*altitude;
            x=spread*cos(angle); y=spread*sin(angle);
            z=sqrt(max(0,world.Radius^2-x.^2-y.^2))-world.Radius-altitude+.06;
            set(obj.LandingShadow,'XData',x,'YData',y,'ZData',z, ...
                'FaceAlpha',.32*max(0,1-altitude/120));
        end

        function buildOrbit(obj,flightOnly)
            p = obj.Palette;
            [x,y,z] = sphere(56);
            % Texture resolution is independent of the low-poly geometry.
            % Build it once: a 57-by-57 color grid makes a coastline texel
            % roughly 28 km wide on the default planet and can mislead pilots
            % when the local ground resolves that same coastline more closely.
            [longitude,latitude] = meshgrid(linspace(-pi,pi,1025), ...
                linspace(-pi/2,pi/2,513));
            directions = [reshape(cos(latitude).*cos(longitude),1,[]); ...
                reshape(cos(latitude).*sin(longitude),1,[]); ...
                reshape(sin(latitude),1,[])];
            [~,rgb] = msp.WorldSurface.sampleFixed(directions);
            colors = reshape(rgb', [size(longitude) 3]);
            if ~flightOnly
                obj.MapGlobeFrame=hgtransform('Parent',obj.OrbitGroup);
                obj.Globe = surface('Parent',obj.MapGlobeFrame,'XData',x,'YData',y,'ZData',z, ...
                    'FaceColor','texturemap','CData',colors,'EdgeColor','none', ...
                    'FaceLighting','gouraud','AmbientStrength',.6,'DiffuseStrength',.55, ...
                    'Tag','msp-map-planet','HitTest','on','PickableParts','all');
            end
            obj.PlanetVertices = [x(:)';y(:)';z(:)'];
            obj.PlanetGridSize = size(x);
            % Planet and craft need independent depth ranges: one UIAxes
            % cannot keep a metre-scale cockpit HUD in front of a kilometre
            % planet without MATLAB's automatic near clipping removing it.
            bg=obj.BackgroundAxes;
            if ~obj.DesignAxes
                bg.Tag='msp-scene-background'; bg.Visible='off'; bg.Color='none';
                bg.Box='off'; bg.DataAspectRatio=[1 1 1]; bg.Projection='perspective';
                bg.SortMethod='depth'; bg.Clipping='off';
            end
            bg.HitTest='on'; bg.PickableParts='all';
            % Ship, pad and near-contact cues retain their metre-scale depth
            % buffer. Terrain shares the more distant celestial layer.
            obj.Ground.Parent = bg;
            bg.Toolbar = [];
            bg.XAxis.Visible = 'off'; bg.YAxis.Visible = 'off'; bg.ZAxis.Visible = 'off';
            disableDefaultInteractivity(bg);
            obj.FlightGlobe = surface('Parent',bg, ...
                'XData',x,'YData',y,'ZData',z,'FaceColor','texturemap', ...
                'CData',colors,'EdgeColor','none', ...
                'FaceLighting','gouraud','AmbientStrength',.65, ...
                'DiffuseStrength',.5,'SpecularStrength',.08, ...
                'Tag','msp-flight-planet','Visible','off', ...
                'HitTest','off','PickableParts','none');
            obj.BackgroundLight=light('Parent',bg,'Position',[-1 -2 4],'Style','infinite', ...
                'Color',[.96 .97 1]);
            if flightOnly
                if ~obj.DesignAxes, bg.Tag='msp-camera-background'; end
                return;
            end
            obj.Atmosphere = surface('Parent',obj.MapGlobeFrame,'XData',x,'YData',y,'ZData',z, ...
                'FaceColor',p.primary,'FaceAlpha',.055,'EdgeColor','none', ...
                'HitTest','off','PickableParts','none');
            a = linspace(0,2*pi,181);
            obj.GraticuleGroup=hgtransform('Parent',obj.OrbitGroup,'Tag','msp-map-graticule');
            for latDeg = [-60 -30 0 30 60]
                c = cosd(latDeg);
                line('Parent',obj.GraticuleGroup,'XData',1.002*c*cos(a), ...
                    'YData',1.002*c*sin(a),'ZData',ones(size(a))*1.002*sind(latDeg), ...
                    'Color',[.12 .32 .38],'LineWidth',.4,'UserData',latDeg, ...
                    'HitTest','off','PickableParts','none');
            end
            obj.PredictedOrbit = line('Parent',obj.OrbitGroup,'XData',nan,'YData',nan, ...
                'ZData',nan,'Color',p.primary,'LineWidth',1.6,'LineStyle','-', ...
                'Tag','msp-current-orbit');
            obj.ManeuverGroup = hgtransform('Parent',obj.OrbitGroup, ...
                'Visible','off','Tag','msp-maneuver-preview');
            obj.ManeuverCoast = line('Parent',obj.ManeuverGroup, ...
                'XData',nan,'YData',nan,'ZData',nan, ...
                'Color',p.warning*.75,'LineWidth',1.3,'LineStyle','-', ...
                'Tag','msp-maneuver-coast','HitTest','off','PickableParts','none');
            obj.ManeuverPath = line('Parent',obj.ManeuverGroup, ...
                'XData',nan,'YData',nan,'ZData',nan, ...
                'Color',p.warning,'LineWidth',2,'LineStyle','-', ...
                'Tag','msp-maneuver-path','HitTest','off','PickableParts','none');
            obj.ManeuverDirection = line('Parent',obj.ManeuverGroup, ...
                'XData',nan,'YData',nan,'ZData',nan, ...
                'Color',p.warning,'LineWidth',1.8, ...
                'Tag','msp-maneuver-burn-direction','HitTest','off','PickableParts','none');
            colors = [.44 .90 .35;.25 .82 1;.76 .47 1];
            obj.ManeuverHandles = gobjects(6,1);
            for k = 1:6
                component = ceil(k/2); directionSign = 1-2*mod(k+1,2);
                color = colors(component,:);
                marker = 'o';
                if directionSign < 0, marker = 'diamond'; end
                obj.ManeuverHandles(k) = line('Parent',obj.ManeuverGroup, ...
                    'XData',nan(1,6),'YData',nan(1,6),'ZData',nan(1,6),'Color',color,'LineWidth',2.5, ...
                    'Marker',marker,'MarkerIndices',2,'MarkerSize',8, ...
                    'MarkerFaceColor',color,'MarkerEdgeColor',color, ...
                    'Tag',sprintf('msp-maneuver-handle-%d',k), ...
                    'UserData',struct('Component',component,'Sign',directionSign), ...
                    'HitTest','on','PickableParts','all');
            end
            % Create the centre after its handles as a first native hit-test
            % preference; the explicit 9 px test covers end-on overlap too.
            obj.ManeuverNode = line('Parent',obj.ManeuverGroup, ...
                'XData',nan,'YData',nan,'ZData',nan,'LineStyle','none', ...
                'Marker','diamond','MarkerSize',9,'Color',p.warning, ...
                'MarkerFaceColor',p.warning,'Tag','msp-maneuver-node', ...
                'HitTest','on','PickableParts','all','UserData',struct('Kind',"maneuver-node"));
            obj.HistoryTrail=msp.HistoryTrail(obj.OrbitGroup,p.primary,'msp-craft-history');
            obj.OrbitTrail=obj.HistoryTrail.Graphic;
            obj.RadialLine = line('Parent',obj.OrbitGroup,'XData',nan,'YData',nan, ...
                'ZData',nan,'Color',[.28 .43 .48],'LineStyle',':', ...
                'HitTest','off','PickableParts','none');
            obj.CraftMarker = line('Parent',obj.OrbitGroup,'XData',nan,'YData',nan, ...
                'ZData',nan,'LineStyle','none','Marker','o','MarkerSize',7, ...
                'MarkerFaceColor',p.white,'MarkerEdgeColor',p.primary, ...
                'Tag','msp-map-spacecraft','HitTest','on','PickableParts','all');
            obj.WorldLabel = text('Parent',obj.OrbitGroup,'Position',[0 0 -1.18], ...
                'String','HOME','Color',p.white,'FontSize',10, ...
                'HorizontalAlignment','center','Interpreter','none', ...
                'Tag','msp-home-label','HitTest','on','PickableParts','all');
        end

        function updateFlight(obj,snapshot)
            if ~isempty(obj.MapCompanions), obj.MapCompanions.hide(); end
            obj.ensureLandingGraphics();
            s = snapshot.State; home = snapshot.World; w=home; t = snapshot.Telemetry;
            localPosition=s.r(:); localVelocity=s.v(:);
            homeId="home"; if isfield(home,'BodyId'), homeId=string(home.BodyId); end
            referenceId=homeId;
            if isfield(snapshot,'Reference')
                reference=snapshot.Reference; referenceId=string(reference.Id);
                if referenceId~=homeId
                    w=reference.World;
                    localPosition=s.r(:)-reference.Center(:);
                    localVelocity=s.v(:)-reference.CenterVelocity(:);
                end
            end
            basis = msp.WorldSurface.localBasis(localPosition,w,s.t);
            attitude = basis'*obj.quaternionMatrix(s.q);
            stage = double(s.stage); offset = 0; engineZ = 0;
            hasLander=isfield(snapshot.Craft,'Lander') && stage<=2;
            fairingAttached=msp.PayloadFairing.attached(snapshot.Craft,s);
            stackTop=20;
            if hasLander
                module=snapshot.Craft.Lander; stackTop=10+module.Height;
                moduleMatrix=diag([module.LegSpan/4.6 module.LegSpan/4.6 module.Height/4 1]);
                moduleMatrix(3,4)=10*(1-module.Height/4);
                obj.LanderGroup.Matrix=moduleMatrix;
            end
            if fairingAttached
                f=snapshot.Craft.Fairing; stackTop=10+f.Height;
                fairingMatrix=diag([f.Radius/2.75 f.Radius/2.75 f.Height/6.4 1]);
                fairingMatrix(3,4)=10*(1-f.Height/6.4);
                obj.FairingGroup.Matrix=fairingMatrix;
            end
            if stage >= 2, offset = 10; engineZ = 10; end
            if stage >= 3, offset = 17; end
            matrix = eye(4); matrix(1:3,1:3) = attitude;
            parts=obj.AssemblyParts;
            if ~isstring(parts), parts=msp.axialParts(snapshot.Craft); end
            if isstring(obj.AssemblyParts), fairingAttached=any(ismember(parts,["巡游着陆器","深空着陆器"])); end
            visibleStage=stage;
            if isstring(obj.AssemblyParts), visibleStage=1; end
            if ~isstring(obj.AssemblyParts) && isfield(snapshot.Craft,'StackStages')
                last=1;
                if s.stackIndex<=numel(snapshot.Craft.StackStages)
                    last=snapshot.Craft.StackStages(s.stackIndex).End;
                end
                parts=parts(1:last); visibleStage=1;
            end
            [offset,stackTop]=obj.updateAxialStack(parts,visibleStage,fairingAttached);
            matrix(1:3,4)=-attitude*[0;0;offset]; obj.RocketGroup.Matrix=matrix;
            engineZ=offset;
            firing = t.thrust > 0 && string(s.phase) ~= "crashed";
            obj.FlameGroup.Visible = obj.onOff(firing);
            flicker = 1+.08*sin(37*s.t)+.04*sin(61*s.t);
            flame = eye(4); flame(3,3) = (3+6*s.throttle)*flicker;
            flame(3,4) = engineZ; obj.FlameGroup.Matrix = flame;
            obj.ChuteGroup.Visible = obj.onOff(logical(s.chute));
            chuteAnchor = attitude*[0;0;stackTop-offset];
            chuteAxis = [0;0;1];
            if s.chute
                bodyRotation = obj.quaternionMatrix(s.q);
                geometry = msp.Aerodynamics.geometry(stage,snapshot.Craft);
                relativeBody = bodyRotation'*(localVelocity ...
                    -cross(msp.WorldSurface.angularVelocity(w),localPosition));
                attachmentAir = relativeBody+cross(s.omega,geometry.attachmentOffset);
                if norm(attachmentAir) > .1
                    chuteAxis = -attitude*attachmentAir/norm(attachmentAir);
                end
                obj.updateChute(chuteAnchor,chuteAxis,s.chuteFraction);
            end
            altitude = max(0,t.altitude);
            obj.updateLandingCues(hasLander && stage==2 && ~fairingAttached,localPosition,basis,w,s.t,altitude,referenceId);
            spaceFlight = obj.isSpaceFlight();
            if spaceFlight && ~obj.SpaceFramed
                % Make the limb visible on first arrival without overriding
                % a player who has already chosen a camera angle.
                if ~obj.CameraAdjusted, obj.Elevation = 35; end
                obj.SpaceFramed = true;
            end
            launchPosition = msp.WorldSurface.launchPosition(home,s.t);
            launchBasis = msp.WorldSurface.localBasis(launchPosition,home,s.t);
            padRotation = basis'*launchBasis;
            padCenter = basis'*(launchPosition-s.r(:));
            heightAbovePad = dot(s.r(:)-launchPosition,launchPosition/norm(launchPosition));
            padVisible = referenceId==homeId && ~isstring(obj.AssemblyParts) && obj.LaunchPadEnabled && ...
                abs(heightAbovePad)<300 && norm(padCenter(1:2))<1000;
            obj.Pad.Visible = obj.onOff(padVisible); obj.PadMark.Visible = obj.onOff(padVisible);
            if padVisible
                obj.Pad.Vertices = (padRotation*(obj.PadVertices'+[0;0;.02])+padCenter)';
                angle = linspace(0,2*pi,65);
                mark=padRotation*[8*cos(angle);8*sin(angle);.03*ones(size(angle))]+padCenter;
                set(obj.PadMark,'XData',mark(1,:),'YData',mark(2,:),'ZData',mark(3,:));
            end
            skyWeight = exp(-altitude/max(1,.4*w.AtmosphereHeight));
            if w.AtmosphereHeight<=0, skyWeight=0; end
            obj.BackgroundColor = obj.Palette.space*(1-skyWeight)+obj.Palette.sky*skyWeight;
            craftHeight = stackTop-offset;
            target = (attitude*[0;0;craftHeight*.5])';
            distance = (2.8*craftHeight+8)*obj.ZoomFactor;
            if s.chute
                target = (chuteAnchor+7*chuteAxis)'; distance = 54*obj.ZoomFactor;
            end
            if obj.CameraMode == "orbit", distance = distance*2; end
            [direction,cameraUp] = obj.cameraFrame();
            cameraPosition = target+distance*direction;
            % Use a complete planet above the local terrain view. A separate
            % native background axes uses units of planet radii with exactly
            % the same camera rays as the foreground metre-scale craft.
            % At low orbit, the chord error of a 56-segment full globe
            % occupies a significant part of the altitude. Sample a curved
            % geographic patch until that error is below 4% of altitude.
            showPlanet = altitude >= max(1500,w.Radius*(1-cos(pi/56))/.04);
            obj.Ground.Visible = obj.onOff(~showPlanet);
            showHome = showPlanet || referenceId~=homeId;
            obj.FlightGlobe.Visible = obj.onOff(showHome);
            localExtent = max(40,distance*2);
            planetCamera = cameraPosition/home.Radius;
            groundExtent=0;
            if ~showPlanet
                % Enclose the tangent horizon for *every* orbit angle at
                % this zoom. Turning the camera leaves surface texels fixed.
                cameraReach = norm(target)+distance;
                maxRadius = w.Radius+altitude+cameraReach;
                horizonRadius = w.Radius*sqrt(max(0,1-(w.Radius/maxRadius)^2));
                span = max(900,1.12*(horizonRadius+cameraReach));
                span = min(.70*w.Radius,span);
                surface=struct();
                if isfield(w,'Surface'), surface=w.Surface; end
                key={referenceId,localPosition,msp.WorldSurface.rotation(w,s.t), ...
                    surface,w.Radius,altitude,span};
                if ~isequal(key,obj.GroundSampleKey)
                    count=81;
                    if isfield(w,'Surface') && isfield(w.Surface,'AlbedoTexture') && ...
                            strlength(string(w.Surface.AlbedoTexture))>0 && altitude>10000
                        count=161;
                    end
                    % Concentrate samples in the visible low-orbit footprint
                    % and expand smoothly from there to the full horizon.
                    u=linspace(-1,1,count);
                    centralSpan=min(span,(2.4*altitude+4*cameraReach)/.75);
                    far=max(0,(abs(u)-.75)/.25);
                    grid=centralSpan*u+(span-centralSpan)*sign(u).*far.^3;
                    [x,y]=meshgrid(grid);
                    z=sqrt(max(0,w.Radius^2-x.^2-y.^2))-w.Radius-altitude;
                    obj.GroundPoints=[x(:)';y(:)';z(:)'];
                    groundPositions=localPosition+basis*obj.GroundPoints;
                    groundRGB=msp.WorldSurface.albedo(groundPositions,w,s.t);
                    normals=obj.GroundPoints;
                    normals(3,:)=normals(3,:)+w.Radius+altitude;
                    normals=normals./vecnorm(normals);
                    set(obj.Ground,'CData',reshape(groundRGB',[count count 3]), ...
                        'VertexNormals',reshape(normals',[count count 3]),'VertexNormalsMode','manual');
                    obj.GroundSampleKey=key;
                end
                % Bound the sky depth relative to the visible surface;
                % a star across the solar system must not clip the runway.
                groundLimit=16*(altitude+cameraReach)/home.Radius;
                vertices=msp.CelestialRenderer.projectSky(obj.GroundPoints/home.Radius,planetCamera,groundLimit);
                groundExtent=max(abs(vertices(:)));
                gridSize=sqrt(size(obj.GroundPoints,2))*[1 1];
                set(obj.Ground,'XData',reshape(vertices(1,:),gridSize), ...
                    'YData',reshape(vertices(2,:),gridSize), ...
                    'ZData',reshape(vertices(3,:),gridSize));
            end
            hiddenBody=""; if ~showPlanet, hiddenBody=referenceId; end
            [physicalExtent,nearRange]=obj.Celestials.flightExtent(s.r,basis,hiddenBody,planetCamera);
            retainSphere=false;
            if showHome
                center = -basis'*s.r(:)/home.Radius;
                rotation = msp.WorldSurface.rotation(home,s.t);
                bodyFrame=basis'*rotation;
                homeRange=norm(center-planetCamera(:));
                companionRange=nearRange;
                retainSphere=showPlanet && homeRange>1.03 && companionRange>homeRange+1 && ...
                    isfield(home,'System') && isfield(home.System,'Metadata') && ...
                    isfield(home.System.Metadata,'ApparentSizeRendering') && ...
                    isequal(home.System.Metadata.ApparentSizeRendering,true);
                if retainSphere
                    physicalExtent=max(physicalExtent,max(abs(center))+1);
                else
                    homeNormals=bodyFrame*obj.PlanetVertices;
                    homeVertices=center+homeNormals;
                    physicalExtent=max(physicalExtent,max(abs(homeVertices(:))));
                end
                nearRange=min(nearRange,max(0,homeRange-1));
            end
            % A distant star must not push MATLAB's automatic near plane
            % through the nearby home planet. Compress the entire sky with
            % the same monotonic camera-relative radial map when needed.
            % Craft, physics and the orbital map retain physical coordinates.
            compressionLimit=inf;
            if ~showPlanet
                compressionLimit=groundLimit;
                nearRange=min(nearRange,max(0,altitude+cameraPosition(3))/home.Radius);
            elseif physicalExtent>32
                % Keep the automatic near plane in front of the near-side
                % surface even when the view also contains distant planets.
                compressionLimit=min(32,max(.04,24*nearRange));
            end
            backgroundExtent=obj.Celestials.updateFlight(s.r,basis,planetCamera,compressionLimit,hiddenBody);
            backgroundExtent=max(backgroundExtent,groundExtent);
            if retainSphere
                % Uniform camera-centred scaling preserves every vertex ray.
                % The entire transformed sphere must stay in front of the
                % closest projected companion, even at an occultation.
                depth=companionRange;
                if isfinite(compressionLimit)
                    depth=compressionLimit/(1+compressionLimit/companionRange);
                end
                scale=min(1,.99*depth/(homeRange+1));
                projectedCenter=planetCamera(:)+scale*(center-planetCamera(:));
                if isempty(obj.FlightGlobeTransform)
                    obj.FlightGlobeTransform=hgtransform('Parent',obj.BackgroundAxes);
                end
                obj.updateGlobeCap(bodyFrame'*(planetCamera(:)-center));
                obj.FlightGlobeTransform.Matrix=[scale*bodyFrame projectedCenter;0 0 0 1];
                backgroundExtent=max(backgroundExtent,max(abs(projectedCenter))+scale);
            elseif showHome
                if ~isequal(obj.FlightGlobe.Parent,obj.BackgroundAxes)
                    set(obj.FlightGlobe,'Parent',obj.BackgroundAxes,'CData',obj.FlightGlobeTexture);
                    obj.FlightGlobeBounds=[];
                end
                vertices=msp.CelestialRenderer.projectSky(homeVertices,planetCamera,compressionLimit);
                set(obj.FlightGlobe,'XData',reshape(vertices(1,:),obj.PlanetGridSize), ...
                    'YData',reshape(vertices(2,:),obj.PlanetGridSize), ...
                    'ZData',reshape(vertices(3,:),obj.PlanetGridSize), ...
                    'VertexNormals',reshape(homeNormals',[obj.PlanetGridSize 3]), ...
                    'VertexNormalsMode','manual');
                backgroundExtent=max(backgroundExtent,max(abs(vertices(:))));
            end
            if showHome || backgroundExtent>0
                extent = 1.05*backgroundExtent;
                bg = obj.BackgroundAxes;
                bg.XLim = [-extent extent]; bg.YLim = [-extent extent];
                bg.ZLim = [-extent extent];
                % Target distance does not affect perspective rays when the
                % view angle is manual. Use unit distance in the planet layer
                % so its automatic depth range need not include ship details.
                obj.setSkyCamera(planetCamera,direction,cameraUp);
            end
            obj.FlightCamera=struct('Target',target,'Distance',distance,'SkyOrigin',planetCamera, ...
                'Compression',compressionLimit,'NearRange',nearRange);
            [lightPosition,hasStar]=obj.Celestials.lightPosition();
            if hasStar
                set(obj.BackgroundLight,'Style','local','Position',(basis'*(lightPosition-s.r(:)/home.Radius))');
                set(obj.MapLight,'Style','infinite','Position',(basis'*(lightPosition-s.r(:)/home.Radius))');
            else
                set(obj.BackgroundLight,'Style','infinite','Position',(basis'*[-1;-2;4])');
                set(obj.MapLight,'Style','infinite','Position',(basis'*[-1;-2;4])');
            end
            % Keep the foreground depth range local to the ship and HUD.
            obj.Axes.XLim = [-localExtent localExtent];
            obj.Axes.YLim = [-localExtent localExtent];
            obj.Axes.ZLim = [-localExtent localExtent];
            obj.setCamera(cameraPosition,target,cameraUp,40);
            if spaceFlight
                obj.ViewLabel.String = 'FLIGHT / 太空自由镜头 · 拖动环绕 · 滚轮缩放';
            else
                obj.ViewLabel.String = 'FLIGHT / 鼠标拖动旋转 · 滚轮缩放';
            end
        end

        function updateGlobeCap(obj,camera)
            % The surface visible from any pointing direction lies in the
            % spherical cap about the subcamera point with half-angle acos(R/d).
            % Keep a padded cap fixed in body coordinates for successive frames.
            texture=obj.FlightGlobeTexture;
            h=size(texture,1)-1; w=size(texture,2)-1;
            grid=pi/24; range=norm(camera);
            lat=round(asin(camera(3)/range)/grid)*grid;
            lon=round(atan2(camera(2),camera(1))/grid)*grid;
            % Snapping both centre coordinates changes angular distance by
            % at most one grid spacing. Include one more to cover mesh edges.
            cap=min(pi,grid*(ceil(acos(1/range)/grid)+2));
            halfWidth=pi;
            if abs(lat)+cap<pi/2, halfWidth=asin(sin(cap)/cos(lat)); end
            south=max(0,floor((.5+(lat-cap)/pi)*h));
            north=min(h,ceil((.5+(lat+cap)/pi)*h));
            if halfWidth==pi, west=0; east=w;
            else
                west=floor((.5+(lon-halfWidth)/(2*pi))*w);
                east=ceil((.5+(lon+halfWidth)/(2*pi))*w);
            end
            bounds=[south north west east];
            if isequal(bounds,obj.FlightGlobeBounds), return; end
            % Wrap at the image seam. The first and last source columns
            % denote the same meridian. Keep native texels at full resolution.
            rgb=texture(1+(south:north),1+mod(west:east,w),:);
            latitude=pi*(linspace(south,north,ceil(112*(north-south)/h)+1)/h-.5);
            longitude=2*pi*(linspace(west,east,ceil(224*(east-west)/w)+1)/w-.5);
            [lonGrid,latGrid]=meshgrid(longitude,latitude);
            x=cos(latGrid).*cos(lonGrid); y=cos(latGrid).*sin(lonGrid); z=sin(latGrid);
            set(obj.FlightGlobe,'Parent',obj.FlightGlobeTransform,'XData',x,'YData',y,'ZData',z, ...
                'CData',rgb,'VertexNormals',cat(3,x,y,z),'VertexNormalsMode','manual');
            obj.FlightGlobeBounds=bounds;
        end

        function updateOrbit(obj,snapshot)
            s = snapshot.State; w = snapshot.World;
            obj.BackgroundColor = obj.Palette.space;
            rotation = msp.WorldSurface.rotation(w,s.t);
            matrix=eye(4); matrix(1:3,1:3)=rotation;
            obj.GraticuleGroup.Matrix=matrix;
            atmosphere=1+max(0,w.AtmosphereHeight)/w.Radius;
            if isempty(obj.MapGlobeBasis) || atmosphere~=obj.MapAtmosphereRatio
                % Upload the textured mesh once in its first inertial frame.
                % Subsequent rotations move both shells through one transform.
                vertices=rotation*obj.PlanetVertices;
                x=reshape(vertices(1,:),obj.PlanetGridSize);
                y=reshape(vertices(2,:),obj.PlanetGridSize);
                z=reshape(vertices(3,:),obj.PlanetGridSize);
                set(obj.Globe,'XData',x,'YData',y,'ZData',z);
                set(obj.Atmosphere,'XData',x*atmosphere,'YData',y*atmosphere,'ZData',z*atmosphere);
                obj.MapGlobeBasis=rotation; obj.MapAtmosphereRatio=atmosphere;
            end
            matrix(1:3,1:3)=rotation*obj.MapGlobeBasis';
            obj.MapGlobeFrame.Matrix=matrix;
            pos = s.r(:)/w.Radius;
            set(obj.CraftMarker,'XData',pos(1),'YData',pos(2),'ZData',pos(3));
            set(obj.RadialLine,'XData',[0 pos(1)],'YData',[0 pos(2)],'ZData',[0 pos(3)]);
            trajectory = obj.predictedTrajectory(snapshot);
            historyDuration=300;
            if isfield(obj.Prediction,'Period') && isfinite(obj.Prediction.Period)
                historyDuration=max(15,min(600,.12*obj.Prediction.Period));
            end
            obj.HistoryTrail.update(obj.History/w.Radius,obj.HistoryTimes,s.t,historyDuration);
            set(obj.PredictedOrbit,'XData',trajectory(1,:),'YData',trajectory(2,:), ...
                'ZData',trajectory(3,:));
            obj.WorldLabel.String = upper(string(w.Name));
            obj.Celestials.updateMap();
            [lightPosition,hasStar]=obj.Celestials.lightPosition();
            if hasStar && ~isempty(obj.HomeMapDaylight)
                obj.HomeMapDaylight.update(rotation'*lightPosition,1);
            end
            if hasStar, set(obj.MapLight,'Style','local','Position',lightPosition');
            else, set(obj.MapLight,'Style','infinite','Position',[-1 -2 4]); end
            extent = min(12,max(1.4,norm(pos)*1.2));
            if ~isempty(obj.ManeuverPlan)
                obj.updatePlannedPrediction(snapshot);
                extent = min(12,max(extent,obj.updateManeuver(w.Radius)));
                if obj.QueueMode && ~isempty(obj.Route) && ~isempty(obj.QueueForecasts) && ...
                        all(cellfun(@(item)norm(item.DeltaVelocity)<=1e-9,obj.QueueForecasts))
                    % A zero-cost node still has a selectable outgoing
                    % route. Draw its shared coast once, split at the node.
                    coast=obj.Route.CoastPath/w.Radius;
                    set(obj.PredictedOrbit,'XData',coast(1,:),'YData',coast(2,:),'ZData',coast(3,:));
                    data=obj.PredictedOrbit.UserData; data.Times=obj.Route.CoastTimes;
                    obj.PredictedOrbit.UserData=data;
                end
            end
            liveActual=obj.Prediction; livePlanned=obj.PlannedPrediction;
            if ~isempty(obj.Route)
                liveActual=obj.Route.ActualTrace; livePlanned=obj.Route.Segments;
            end
            if obj.ManeuverDraft
                obj.LiveEncounters.setPickEnabled(false);
                encounterPoints=obj.MapEncounterPoints;
            elseif ~isempty(obj.ForecastScheduler)
                encounterPoints=[obj.Encounter.update(snapshot) ...
                    obj.LiveEncounters.updateCached(snapshot,obj.ForecastPickEnabled && obj.ManeuverEditable)];
            else
                obj.LiveEncounters.setPickEnabled(true);
                encounterPoints=[obj.Encounter.update(snapshot) ...
                    obj.LiveEncounters.update(snapshot,liveActual,livePlanned)];
            end
            obj.MapSystemFrameReady=false;
            obj.MapBodyCenters=zeros(3,1); obj.MapBodyRadii=1;
            if isfield(snapshot,'Celestial') && ~isempty(snapshot.Celestial)
                bodies=snapshot.Celestial;
                home=string({bodies.Id})==string(w.BodyId);
                obj.MapBodyCenters=([bodies.Position]-bodies(home).Position(:))/w.Radius;
                obj.MapBodyRadii=[bodies.Radius]/w.Radius;
            end
            obj.MapTrajectory=trajectory; obj.MapEncounterPoints=encounterPoints;
            obj.MapBaseExtent=extent; obj.MapReady=true;
            obj.MapPredictionRevision=obj.PredictionRevision;
            obj.updateOrbitCamera(snapshot);
        end

        function updateOrbitCamera(obj,snapshot)
            w=snapshot.World; pos=snapshot.State.r(:)/w.Radius;
            trajectory=obj.MapTrajectory; encounterPoints=obj.MapEncounterPoints;
            extent=obj.MapBaseExtent;
            [direction,cameraUp] = obj.cameraFrame();
            if (obj.MapFocus=="system" || ~isnan(obj.MapDistance)) && ~obj.MapSystemFrameReady
                [obj.MapSystemCenter,obj.MapSystemRadius]=obj.Celestials.systemFrame();
                obj.MapSystemFrameReady=true;
            end
            viewport=getpixelposition(obj.Axes);
            aspect=max(1,viewport(3))/max(1,viewport(4));
            % Distance to enclose a sphere in the narrower perspective cone.
            fit=1/sin(atan(tand(19)*min(1,aspect)));
            % At closest inspection the apparent disc still fits inside
            % 88% of the viewport's shorter dimension, including atmosphere.
            discFit=1/sin(atan(.88*tand(19)*min(1,aspect)));
            target=[0 0 0]; minimum=discFit*obj.MapAtmosphereRatio;
            distance=max(3*extent,1.4*minimum);
            if obj.MapFocus == "system"
                target=obj.MapSystemCenter; systemExtent=obj.MapSystemRadius;
                if msp.GravityModel.isNBody(w)
                    % Include the spacecraft prediction without imposing the
                    % former 12R cut-off. Local planet/body focus still uses
                    % its own camera scale, rather than fitting the future.
                    paths=[trajectory encounterPoints];
                    if ~isempty(obj.PlannedPrediction)
                        paths=[paths obj.PlannedCoast/w.Radius ...
                            obj.PlannedPrediction.Positions/w.Radius];
                    elseif obj.GeometryOnlyManeuver
                        paths=[paths obj.ManeuverPlan.CoastPath/w.Radius ...
                            obj.ManeuverPlan.PlannedPath/w.Radius];
                    end
                    paths=paths(:,all(isfinite(paths),1));
                    if ~isempty(paths)
                        systemExtent=max(systemExtent,1.05*max(vecnorm(paths-target',2,1)));
                    end
                end
                extent=max(extent,max(abs(target))+systemExtent);
                distance=fit*systemExtent; minimum=.01*systemExtent;
            elseif startsWith(obj.MapFocus,"body:")
                [target,bodyRadius]=obj.Celestials.bodyFocus(extractAfter(obj.MapFocus,"body:"));
                if string(w.BodyId)==extractAfter(obj.MapFocus,"body:")
                    bodyRadius=bodyRadius*obj.MapAtmosphereRatio;
                end
                minimum=discFit*bodyRadius; distance=1.4*minimum;
                extent=max(extent,max(abs(target))+1.2*bodyRadius);
            end
            if obj.MapFocus == "craft", target = pos'; end
            if obj.MapFocus == "maneuver", target = obj.nodePosition(obj.SelectedQueueIndex,obj.ManeuverPlan)'/w.Radius; end
            if ismember(obj.MapFocus,["craft","maneuver"])
                % A local map frame makes the selected object useful as the
                % orbit centre, rather than retaining a whole-planet zoom.
                distance=1.35; minimum=1e-5;
                extent = max(extent,max(abs(target))+.4);
            end
            obj.MapNearDistance=minimum;
            if ~isnan(obj.MapDistance)
                systemRadius=norm(obj.MapSystemCenter-target)+obj.MapSystemRadius;
                maximum=max(2*fit*systemRadius,8*distance);
                distance=min(maximum,max(minimum,obj.MapDistance));
                obj.MapDistance=distance;
            end
            if ismember(obj.MapFocus,["craft","maneuver"])
                [direction,cameraUp]=obj.clearLocalHorizon(target,distance,direction,cameraUp);
            end
            % If the eye lands inside any body, move it to the outward
            % intersection of the same ray with that body's padded surface.
            offsets=obj.MapBodyCenters-target(:);
            radii=obj.MapBodyRadii+min(.02*obj.MapBodyRadii,.01*distance);
            for k=1:numel(radii)
                inside=vecnorm(offsets-distance*direction(:))<radii;
                if ~any(inside), break; end
                along=direction*offsets(:,inside);
                across=offsets(:,inside)-direction(:)*along;
                distance=max(along+sqrt(max(0,radii(inside).^2-sum(across.^2,1))));
            end
            if ~isnan(obj.MapDistance)
                extent=max(extent,max(abs(target))+min(systemRadius,distance*tand(19)*max(1,aspect)));
            end
            cameraPosition = target+distance*direction;
            if ~isempty(obj.ManeuverDragCameraPosition)
                cameraPosition = obj.ManeuverDragCameraPosition;
                target = obj.ManeuverDragCameraTarget;
            end
            frozenLimits=obj.ManeuverDragLimits;
            if ~isempty(obj.OrbitNodeDragCapture)
                capture=obj.OrbitNodeDragCapture;
                cameraPosition=capture.Camera.Position; target=capture.Camera.Target;
                cameraUp=capture.Camera.UpVector; frozenLimits=capture.Limits;
            end
            low=-extent*[1 1 1]; high=-low;
            if ~isempty(frozenLimits)
                low=frozenLimits(:,1); high=frozenLimits(:,2);
            elseif startsWith(obj.MapFocus,"body:") && distance<=8*minimum
                % Fit the depth buffer around the inspected body. Bounds
                % spanning Earth to Neptune can clip its camera-facing side.
                halfSpan=max(2*bodyRadius,distance*tand(19)*max(1,aspect));
                low=target-halfSpan; high=target+halfSpan;
            end
            obj.Axes.XLim=[low(1) high(1)]; obj.Axes.YLim=[low(2) high(2)];
            obj.Axes.ZLim=[low(3) high(3)];
            obj.setCamera(cameraPosition,target,cameraUp,38);
            if ~isempty(obj.ManeuverPlan), obj.updateManeuverHandles(w.Radius); end
            obj.ViewLabel.String = {'ORBIT / 青：当前轨道 · 灰：飞行轨迹'; ...
                '点击轨道添加节点 · 双击天体聚焦'};
            if ~isempty(obj.ManeuverPlan)
                obj.ViewLabel.String = {'ORBIT / 青：当前轨道 · 橙：机动轨道'; ...
                    '拖动节点调整时间 · 点击展开方向手柄 · 双击天体聚焦'};
            end
        end

        function [direction,up]=clearLocalHorizon(obj,target,distance,direction,up)
            % Looking at a low orbiter from behind its planet would hide
            % the target. Limit the elevation of the eye at the local limb.
            radial=target(:)-obj.MapBodyCenters;
            ranges=vecnorm(radial);
            [ratio,index]=min(ranges./obj.MapBodyRadii);
            if ratio>2 || ratio<1e-8, return; end
            n=radial(:,index)'/ranges(index);
            radius=obj.MapBodyRadii(index);
            h=ranges(index);
            tangent=sqrt(max(0,(h-radius)*(h+radius)));
            if distance<tangent
                limit=(radius^2-h^2-distance^2)/(2*h*distance);
            else
                limit=-tangent/h;
            end
            if h<=radius*(1+1e-8), limit=max(limit,.05); end
            cosine=dot(direction,n);
            if cosine>=limit, return; end
            lateral=direction-cosine*n;
            if norm(lateral)<1e-8, lateral=up-dot(up,n)*n; end
            old=direction;
            direction=limit*n+sqrt(max(0,1-limit^2))*lateral/norm(lateral);
            up=up-dot(up,direction)*direction;
            if norm(up)<1e-8, up=old-dot(old,direction)*direction; end
            up=up/norm(up);
        end

        function trajectory=predictedTrajectory(obj,snapshot)
            s=snapshot.State; w=snapshot.World;
            if ~isempty(obj.OrbitNodeDragCapture) && obj.OrbitNodeDragCapture.Kind=="actual"
                trajectory=obj.OrbitNodeDragCapture.Points;
                obj.PredictedOrbit.UserData=obj.OrbitNodeDragCapture.PathData;
                return;
            end
            source=struct('Time',s.t,'Position',s.r(:),'Velocity',s.v(:), ...
                'Phase',string(s.phase),'Stage',s.stage);
            stale=isempty(obj.Prediction) || ~isequaln(obj.PredictionWorld,w);
            if ~stale
                previous=obj.PredictionSource;
                elapsed=s.t-previous.Time;
                stale=elapsed<0 || elapsed>=2 || previous.Phase~=source.Phase || ...
                    previous.Stage~=source.Stage;
                if elapsed==0
                    stale=stale || norm(source.Position-previous.Position)>.01 || ...
                        norm(source.Velocity-previous.Velocity)>.001;
                elseif ~stale && numel(obj.Prediction.Times)>1
                    % A staging burn/impulse should not leave an unrelated
                    % forecast on screen until the ordinary refresh interval.
                    expected=interp1(obj.Prediction.Times,obj.Prediction.Velocities',s.t,'linear','extrap')';
                    stale=norm(source.Velocity-expected)>2;
                end
            end
            if ~isempty(obj.ForecastScheduler)
                obj.ForecastPending=stale || ~obj.ForecastHasResult || ~isequaln(obj.ForecastNodes,msp.MapForecast.nodeKey(obj.QueueForecasts));
                obj.requestForecast(snapshot);
                if isempty(obj.Prediction)
                    obj.Prediction=struct('Times',s.t,'Positions',s.r(:),'Velocities',s.v(:));
                    obj.PredictionWorld=w; obj.PredictionSource=source;
                end
                obj.ForecastPickEnabled=~obj.ManeuverDraft && obj.forecastCoherent(snapshot);
            elseif stale
                if source.Phase=="flight"
                    obj.Prediction=obj.predictCurve(snapshot,s.t,s.r,s.v);
                else
                    obj.Prediction=struct('Times',s.t,'Positions',s.r(:),'Velocities',s.v(:));
                end
                obj.PredictionWorld=w; obj.PredictionSource=source;
                obj.PredictionRevision=obj.PredictionRevision+1;
                obj.PredictionClock=tic;
            end
            % Discard elapsed samples. The current vessel remains attached
            % to the start of the cached, time-directed coast curve.
            future=obj.Prediction.Times>s.t+1e-9;
            trajectory=[s.r(:) obj.Prediction.Positions(:,future)]/w.Radius;
            obj.PredictedOrbit.HitTest=obj.onOff(obj.ForecastPickEnabled);
            if obj.ForecastPickEnabled, obj.PredictedOrbit.PickableParts='all';
            else, obj.PredictedOrbit.PickableParts='none'; end
            model="kepler"; if msp.GravityModel.isNBody(w), model="nbody"; end
            obj.PredictedOrbit.UserData=struct('Model',model,'Kind',"spacecraft-orbit", ...
                'SourceEpoch',obj.PredictionSource.Time,'Times',[s.t obj.Prediction.Times(future)], ...
                'Revision',obj.PredictionRevision);
            if isfield(obj.Prediction,'IsPeriodic')
                obj.PredictedOrbit.UserData.IsPeriodic=obj.Prediction.IsPeriodic;
                obj.PredictedOrbit.UserData.Period=obj.Prediction.Period;
            end
        end

        function trace=predictCurve(~,snapshot,epoch,position,velocity)
            trace=msp.MapForecast.predictCurve(snapshot,epoch,position,velocity);
        end

        function requestForecast(obj,snapshot)
            if isempty(obj.ForecastScheduler) || ~obj.ForecastPending || obj.ForecastInFlight || ...
                    (~isempty(obj.ForecastClock) && toc(obj.ForecastClock)<obj.ForecastRefreshSeconds)
                return;
            end
            obj.ForecastInFlight=true; obj.ForecastToken=obj.ForecastToken+1;
            obj.ForecastClock=tic; obj.ForecastRequestIsDraft=obj.ManeuverDraft;
            nodes=obj.QueueForecasts;
            if obj.ManeuverDraft, nodes=obj.draftForecasts(); end
            try
                obj.ForecastScheduler(snapshot,nodes,obj.ForecastToken);
            catch ex
                obj.ForecastInFlight=false;
                rethrow(ex);
            end
        end

        function coherent=forecastCoherent(obj,snapshot)
            s=snapshot.State;
            coherent=obj.ForecastHasResult && ~isempty(obj.Prediction) && ~isempty(obj.PredictionSource) && ...
                isequaln(obj.PredictionWorld,snapshot.World) && ...
                obj.PredictionSource.Stage==s.stage && obj.PredictionSource.Phase==string(s.phase) && ...
                s.t>=obj.PredictionSource.Time && s.t<=obj.Prediction.Times(end) && ...
                isequaln(obj.ForecastNodes,msp.MapForecast.nodeKey(obj.QueueForecasts));
            if ~coherent, return; end
            expected=msp.OrbitCurve.sampleTrace(obj.Prediction,s.t);
            coherent=norm(expected(1:3)-s.r(:))<=max(10,norm(s.r)*1e-5) && ...
                norm(expected(4:6)-s.v(:))<=.5;
        end

        function updatePlannedPrediction(obj,snapshot)
            if obj.ManeuverDraft, return; end
            if ~isempty(obj.ForecastScheduler), return; end
            obj.ForecastPending=false;
            s=snapshot.State;
            if obj.GeometryOnlyManeuver, return; end
            nodes=obj.QueueForecasts;
            if isempty(nodes)
                obj.PlannedPrediction=[]; obj.PlannedSource=[]; obj.PlannedCoast=zeros(3,0); obj.Route=[];
                return;
            end
            source=struct('Nodes',{nodes},'Time',s.t,'Position',s.r(:),'Velocity',s.v(:),'Stage',s.stage);
            if isequaln(obj.PlannedSource,source), return; end
            if ~isempty(obj.PlannedSource)
                previous=obj.PlannedSource;
                if s.t>previous.Time && s.t-previous.Time<2 && previous.Stage==s.stage && ...
                        obj.sameForecast(previous.Nodes,nodes) && obj.PredictionSource.Time<=previous.Time
                    return;
                end
            end
            obj.Route=msp.ManeuverRoute.build(snapshot,nodes,obj.Prediction);
            obj.PlannedCoast=obj.Route.CoastPath;
            paths=cell(1,numel(obj.Route.Segments));
            for k=1:numel(paths), paths{k}=[obj.Route.Segments(k).Trace.Positions nan(3,1)]; end
            positions=zeros(3,0);
            if ~isempty(paths), positions=[paths{:}]; end
            obj.PlannedPrediction=struct('Positions',positions);
            obj.PlannedSource=source;
        end

        function extent = updateManeuver(obj,radius)
            plan = obj.ManeuverPlan;
            set(obj.ManeuverHandles,'Visible',obj.onOff(obj.ManeuverExpanded && obj.ManeuverEditable));
            obj.ManeuverDirection.Visible=obj.onOff(obj.ManeuverExpanded && obj.ManeuverEditable);
            node = obj.nodePosition(obj.SelectedQueueIndex,plan)/radius;
            coast = plan.CoastPath/radius;
            path = plan.PlannedPath/radius;
            if ~isempty(obj.PlannedPrediction)
                coast=obj.PlannedCoast/radius;
                path=obj.PlannedPrediction.Positions/radius;
            end
            set(obj.ManeuverNode,'XData',node(1),'YData',node(2),'ZData',node(3));
            set(obj.ManeuverCoast,'XData',coast(1,:),'YData',coast(2,:),'ZData',coast(3,:));
            set(obj.ManeuverPath,'XData',path(1,:),'YData',path(2,:),'ZData',path(3,:));
            obj.ManeuverPath.UserData=struct('Kind',"maneuver-route");
            obj.ManeuverPath.HitTest=obj.onOff(obj.ManeuverEditable && ~obj.ManeuverDraft && obj.ForecastPickEnabled);
            if obj.ManeuverEditable && ~obj.ManeuverDraft && obj.ForecastPickEnabled, obj.ManeuverPath.PickableParts='all';
            else, obj.ManeuverPath.PickableParts='none'; end
            obj.syncQueueMarkers();
            delta = plan.DeltaVelocity(:);
            % A zero-cost node has the same trajectory as the unburned
            % craft. Drawing both curves creates alternating depth fragments.
            hasBurn=norm(delta)>1e-9 && (~isempty(obj.PlannedPrediction) || obj.GeometryOnlyManeuver);
            if ~isempty(obj.QueueForecasts)
                hasBurn=any(cellfun(@(item)norm(item.DeltaVelocity)>1e-9,obj.QueueForecasts));
            end
            if obj.QueueMode && ~isempty(obj.QueueForecasts), hasBurn=true; end
            obj.ManeuverCoast.Visible=obj.onOff(hasBurn);
            obj.ManeuverPath.Visible=obj.onOff(hasBurn);
            arrow = nan(3,1);
            if hasBurn && norm(delta)>1e-9
                direction = delta/norm(delta);
                reference = [0;0;1];
                if abs(dot(reference,direction)) > .95, reference = [1;0;0]; end
                side = cross(direction,reference); side = side/norm(side);
                tip = node+.12*direction;
                % A fixed map-scale arrow indicates direction, not delta-v
                % magnitude. The numerical burn budget lives in the panel.
                arrow = [node tip nan(3,1) tip-.035*direction+.018*side ...
                    tip tip-.035*direction-.018*side];
            end
            set(obj.ManeuverDirection,'XData',arrow(1,:), ...
                'YData',arrow(2,:),'ZData',arrow(3,:));
            points = [node coast path];
            points = points(:,all(isfinite(points),1));
            extent = 1.4;
            if ~isempty(points), extent = max(extent,1.2*max(vecnorm(points,2,1))); end
        end

        function updateManeuverHandles(obj,radius)
            plan = obj.ManeuverPlan; node = obj.nodePosition(obj.SelectedQueueIndex,plan)/radius;
            camera = obj.Axes.CameraPosition(:);
            forward = obj.Axes.CameraTarget(:)-camera; forward = forward/norm(forward);
            right = cross(forward,obj.Axes.CameraUpVector(:)); right = right/norm(right);
            up = cross(right,forward);
            relative = node-camera;
            depth = max(.01,dot(relative,forward));
            lateral = [dot(relative,right);dot(relative,up)];
            pixels = getpixelposition(obj.Axes);
            focalPixels = max(80,pixels(4))/(2*tand(obj.Axes.CameraViewAngle/2));
            for k = 1:numel(obj.ManeuverHandles)
                data = obj.ManeuverHandles(k).UserData;
                direction = data.Sign*plan.Basis(:,data.Component);
                side = plan.Basis(:,mod(data.Component,3)+1);
                along = dot(direction,forward);
                projected = [dot(direction,right);dot(direction,up)];
                slope = focalPixels*norm(projected*depth-lateral*along)/depth^2;
                denominator = slope*depth-40*along;
                length = 1;
                if denominator>1e-9, length = 40*depth/denominator; end
                % Solve for a ~40 logical-pixel tip displacement, with
                % bounded map size when an axis is almost end-on.
                length = max(.01,min(1,length));
                if isequal(k,obj.ManeuverDragHandle)
                    length = obj.ManeuverDragDisplayLength;
                end
                tip = node+length*direction;
                vertices = [node+.2*length*direction tip nan(3,1) ...
                    tip-.25*length*direction+.12*length*side tip ...
                    tip-.25*length*direction-.12*length*side];
                set(obj.ManeuverHandles(k),'XData',vertices(1,:), ...
                    'YData',vertices(2,:),'ZData',vertices(3,:));
            end
        end

        function bounds = elevationBounds(obj)
            if obj.ViewMode == "orbit" || obj.isSpaceFlight()
                bounds = [-90 90];
            else
                bounds = [-5 85];
            end
        end

        function result = isSpaceFlight(obj)
            atmosphere=inf;
            if ~isempty(obj.LastSnapshot)
                atmosphere=obj.LastSnapshot.World.AtmosphereHeight;
                if isfield(obj.LastSnapshot,'Reference')
                    atmosphere=obj.LastSnapshot.Reference.World.AtmosphereHeight;
                end
            end
            result = ~isempty(obj.LastSnapshot) && ...
                obj.LastSnapshot.State.phase == "flight" && ...
                obj.LastSnapshot.Telemetry.altitude >= atmosphere;
        end

        function [direction,up] = cameraFrame(obj)
            % Near the surface retain the ground camera limits. Outside the
            % atmosphere the craft view has the same freedom as the map.
            bounds = obj.elevationBounds();
            el = min(bounds(2),max(bounds(1),obj.Elevation));
            az = obj.Azimuth;
            direction = [cosd(el)*cosd(az),cosd(el)*sind(az),sind(el)];
            % The meridian tangent is a valid screen-up at both exact poles;
            % fixed world +Z would be parallel to the viewing direction.
            up = [-sind(el)*cosd(az),-sind(el)*sind(az),cosd(el)];
        end

        function setSkyCamera(obj,position,direction,up)
            targetDistance=min(1,obj.BackgroundAxes.XLim(2));
            set(obj.BackgroundAxes,'CameraPosition',position,'CameraTarget',position-targetDistance*direction, ...
                'CameraUpVector',up,'CameraViewAngle',40);
        end

        function setCamera(obj,position,target,up,angle)
            set(obj.Axes,'CameraPosition',position,'CameraTarget',target, ...
                'CameraUpVector',up,'CameraViewAngle',angle, ...
                'CameraPositionMode','manual','CameraTargetMode','manual', ...
                'CameraUpVectorMode','manual','CameraViewAngleMode','manual');
            forward = target-position; distance = norm(forward);
            forward = forward/distance;
            right = cross(forward,up); right = right/norm(right);
            screenUp = cross(right,forward);
            pixels = getpixelposition(obj.Axes);
            aspect = max(.2,pixels(3)/max(1,pixels(4)));
            if obj.ViewMode=="orbit"
                obj.Celestials.setMapView(position,forward,right,screenUp,angle,pixels(3:4));
                obj.MapCompanions.update(obj.LastSnapshot,obj.MapFocus,position,target, ...
                    [right;screenUp;-forward],angle,pixels(3:4));
            end
            if ~isempty(obj.BackgroundContainer) && isgraphics(obj.BackgroundContainer) && ...
                    ~isequal(obj.BackgroundContainer.BackgroundColor,obj.BackgroundColor)
                obj.BackgroundContainer.BackgroundColor = obj.BackgroundColor;
            end
            % Put HUD text on a near camera-facing plane, ahead of the scene.
            hudDepth = distance*.08;
            hudHalfHeight = hudDepth*tand(angle/2);
            obj.ViewLabel.Position = position+hudDepth*forward ...
                -.95*hudHalfHeight*aspect*right+.92*hudHalfHeight*screenUp;
        end

        function [base,top]=updateAxialStack(obj,parts,stage,fairing)
            % Cut the same production meshes at their axial interfaces.
            sep=find(parts=="分离环",1); if isempty(sep), sep=0; end
            key=join(["stack",reshape(parts,1,[]),string(stage),string(fairing)],"|");
            if ~isequal(key,obj.StackKey) || isempty(obj.StackGroup) || ~isgraphics(obj.StackGroup)
                if ~isempty(obj.StackGroup) && isgraphics(obj.StackGroup), delete(obj.StackGroup); end
                obj.StackGroup=hgtransform('Parent',obj.RocketGroup,'Tag','msp-assembled-stack');
                obj.StackBase=zeros(1,numel(parts)+1);
                z=0;
                preset=isequal(parts,msp.axialParts(struct())) || ...
                    isequal(parts,msp.axialParts(struct('Lander',true)));
                for j=numel(parts):-1:1
                    group=hgtransform('Parent',obj.StackGroup,'Tag',char(parts(j)));
                    setappdata(group,'AxialIndex',j);
                    if preset && j>=sep
                        cuts=[0 3.3 6.1 8.9 10]; k=numel(parts)-j+1;
                        h=cuts(k+1)-cuts(k);
                        obj.meshSlice(group,obj.BoosterGroup,cuts(k),cuts(k+1),z,h);
                    elseif preset && ismember(parts(j),["短油箱","轨道发动机"])
                        cuts=[10 11.2 14.1 17]; k=sep-j; h=cuts(k+1)-cuts(k);
                        obj.meshSlice(group,obj.UpperGroup,cuts(k),cuts(k+1),z,h);
                    else
                        h=obj.drawAxialPart(group,parts(j),z,j>sep,fairing);
                    end
                    if (stage>=2 && j>=sep && sep>0) || (stage>=3 && parts(j)~="返回舱")
                        group.Visible='off';
                    end
                    obj.StackBase(j)=z; z=z+h;
                end
                obj.StackBase(end)=z;
                obj.StackHighlight=line('Parent',obj.StackGroup,'Color',obj.Palette.primary, ...
                    'LineWidth',2,'HitTest','off','Tag','msp-part-selection');
                obj.StackSocket=line('Parent',obj.StackGroup,'Color',[.45 1 .38], ...
                    'LineWidth',5,'Visible','off','HitTest','off','PickableParts','none','Tag','msp-stack-socket');
                set(findall(obj.StackGroup,'Type','surface'),'HitTest','on','PickableParts','visible');
                set(findall(obj.StackGroup,'Type','patch'),'HitTest','on','PickableParts','visible');
                set([obj.BoosterGroup obj.UpperGroup obj.CapsuleGroup obj.LanderGroup obj.FairingGroup],'Visible','off');
                obj.StackKey=key;
            end
            top=obj.StackBase(end); base=0;
            if stage==2 && sep>1, base=obj.StackBase(sep-1);
            elseif stage==3 && ~isempty(parts), base=obj.StackBase(1); end
            i=obj.AssemblyIndex;
            if i>0 && i<=numel(parts)
                theta=linspace(0,2*pi,49);
                set(obj.StackHighlight,'XData',1.4*cos(theta),'YData',1.4*sin(theta), ...
                    'ZData',(obj.StackBase(i)+.2)*ones(size(theta)),'Visible','on');
            else
                obj.StackHighlight.Visible='off';
            end
        end

        function h=drawAxialPart(obj,group,id,z,lowerStage,fairing)
                    switch id
                        case "返回舱"
                            obj.meshSlice(group,obj.CapsuleGroup,17,20,z,3); h=3;
                        case {"巡游着陆器","深空着陆器"}
                            h=4; obj.meshSlice(group,obj.LanderGroup,10,14,z,h);
                            if fairing
                                obj.meshSlice(group,obj.FairingGroup,9.7,16.4,z,6.7);
                            end
                        case "重型助推级"
                            h=11; obj.meshSlice(group,obj.BoosterGroup,0,9.4,z,h);
                        case "转移上面级"
                            h=7; obj.meshSlice(group,obj.UpperGroup,10,17,z,h);
                        case "主发动机"
                            h=3.3; obj.meshSlice(group,obj.BoosterGroup,0,3.3,z,h);
                        case "轨道发动机"
                            h=1.2; obj.meshSlice(group,obj.UpperGroup,10,11.2,z,h);
                        case "分离环"
                            h=.4; obj.meshSlice(group,obj.BoosterGroup,8.9,9.4,z,h);
                        otherwise
                            h=1.6; if id=="长油箱", h=3.2; end
                            if lowerStage
                                obj.meshSlice(group,obj.BoosterGroup,3.3,9.4,z,h);
                            else
                                obj.meshSlice(group,obj.UpperGroup,11.2,16.4,z,h);
                            end
                    end
        end

        function meshSlice(~,parent,source,lo,hi,z,height)
            group=hgtransform('Parent',parent);
            scale=height/(hi-lo); matrix=eye(4); matrix(3,3)=scale;
            matrix(3,4)=z-lo*scale; group.Matrix=matrix;
            if strcmp(source.Tag,'msp-lander-body')
                % No clipping of oblique leg struts.
                copyobj(source.Children,group); return;
            end
            % Close the exposed cut planes, including shoulders where two
            % adjacent pieces have different diameters.
            for level=[lo hi]
                radius=0; faceColor=[.5 .54 .58];
                for skin=reshape(findall(source,'-depth',1,'Type','surface'),1,[])
                    levels=skin.ZData(:,1);
                    if level<levels(1) || level>levels(end), continue; end
                    r=interp1(levels,hypot(skin.XData(:,1),skin.YData(:,1)),level);
                    if r>radius, radius=r; faceColor=skin.FaceColor; end
                end
                if radius>0
                    theta=linspace(0,2*pi,17);
                    patch(group,radius*cos(theta),radius*sin(theta),level*ones(size(theta)), ...
                        faceColor,'EdgeColor','none','Tag','msp-interface-cap');
                end
            end
            for item=reshape(source.Children,1,[])
                if isa(item,'matlab.graphics.primitive.Surface')
                    levels=item.ZData(:,1);
                    if levels(end)<=lo || levels(1)>=hi, continue; end
                    levelsOut=unique([max(lo,levels(1));levels(levels>lo & levels<hi);min(hi,levels(end))]);
                    h=copyobj(item,group);
                    h.XData=interp1(levels,item.XData,levelsOut);
                    h.YData=interp1(levels,item.YData,levelsOut);
                    h.ZData=repmat(levelsOut,1,size(item.ZData,2));
                else
                    if ~isa(item,'matlab.graphics.primitive.Patch') || max(item.Vertices(:,3))>lo && min(item.Vertices(:,3))<hi
                        copyobj(item,group);
                    end
                end
            end
        end

        function tube(~,parent,z,r,color)
            theta = linspace(0,2*pi,17);
            x = r(:)*cos(theta); y = r(:)*sin(theta);
            surface('Parent',parent,'XData',x,'YData',y, ...
                'ZData',repmat(z(:),1,numel(theta)), ...
                'FaceColor',color,'EdgeColor','none','FaceLighting','gouraud', ...
                'AmbientStrength',.55,'DiffuseStrength',.65,'SpecularStrength',.15);
        end

        function updateChute(obj,anchor,direction,fraction)
            % Capsule attachment rotates with the body. The taut lines and
            % canopy extend opposite air-relative velocity, like drag. This
            % is a visual massless canopy, not a separate simulated body.
            reference = [0;0;1];
            if abs(dot(reference,direction)) > .95, reference = [1;0;0]; end
            right = cross(reference,direction); right = right/norm(right);
            forward = cross(direction,right);
            matrix = eye(4); matrix(1:3,1:3) = [right forward direction];
            matrix(1:3,4) = anchor;
            obj.ChuteGroup.Matrix = matrix;
            inflation = sqrt(max(.0025,min(1,fraction)));
            radius = 8*inflation;
            % Rope length stays fixed while the canopy spreads during the
            % same three-second inflation used for its aerodynamic area.
            height = sqrt(10^2+8^2-radius^2);
            theta = obj.ChuteTheta; phi = obj.ChutePhi;
            set(obj.ChuteCanopy,'XData',radius*sin(phi).*cos(theta), ...
                'YData',radius*sin(phi).*sin(theta), ...
                'ZData',height+4*inflation*cos(phi));
            ropes = nan(3,24);
            for k = 1:8
                angle = (k-1)*pi/4;
                ropes(:,3*k-2:3*k) = [zeros(3,1), ...
                    [radius*cos(angle);radius*sin(angle);height],nan(3,1)];
            end
            set(obj.ChuteRopes,'XData',ropes(1,:),'YData',ropes(2,:), ...
                'ZData',ropes(3,:));
        end
    end

    methods (Static, Access = private)
        function matchPlacement(target,source)
            if isa(source.Parent,'matlab.ui.container.GridLayout')
                target.Layout.Row=source.Layout.Row; target.Layout.Column=source.Layout.Column;
            else
                target.Units=source.Units; target.Position=source.Position;
            end
        end

        function same=sameForecast(before,after)
            same=numel(before)==numel(after);
            if ~same, return; end
            for k=1:numel(before)
                a=before{k}; b=after{k};
                if isfield(a,'EffectiveEpoch'), a=rmfield(a,'EffectiveEpoch'); end
                if isfield(b,'EffectiveEpoch'), b=rmfield(b,'EffectiveEpoch'); end
                if ~isequaln(a,b), same=false; return; end
            end
        end

        function [epoch,hit,distance]=pickBounded(points,times,mouse,camera,viewport,lower,upper)
            [epoch,~,hit,distance]=msp.OrbitPicking.pickBounded( ...
                points,times,mouse,camera,viewport,lower,upper,12);
        end

        function state=keplerState(position,velocity,mu,elapsed)
            [position,velocity]=msp.ManeuverPlanner.propagate(position,velocity,mu,elapsed);
            state=[position(:);velocity(:)];
        end
        function value = onOff(condition)
            if condition, value = 'on'; else, value = 'off'; end
        end

        function rotation = quaternionMatrix(q)
            q = q(:); q = q/max(norm(q),eps);
            w=q(1); x=q(2); y=q(3); z=q(4);
            rotation = [1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y); ...
                2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x); ...
                2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)];
        end

        function points = osculatingOrbit(r,v,mu,radius)
            points = nan(3,321); h = cross(r,v); hn = norm(h);
            if hn<1e-6 || norm(r)<1 || mu<=0, return; end
            evec = cross(v,h)/mu-r/norm(r); e = norm(evec);
            if e>1e-7, p = evec/e; else, p = r/norm(r); end
            q = cross(h/hn,p); parameter = hn^2/mu;
            angle = linspace(-pi,pi,321);
            denominator = 1+e*cos(angle); rr = parameter./denominator;
            points = (p*cos(angle)+q*sin(angle)).*rr/radius;
            invalid = denominator<=0 | rr<radius*.999 | rr>radius*20;
            points(:,invalid) = nan;
        end
    end
end
