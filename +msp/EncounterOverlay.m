classdef EncounterOverlay < handle
    %ENCOUNTEROVERLAY Future encounter geometry in the home-relative map.
    % Target and craft markers always represent the same future epoch.
    properties (Access=private)
        Group
        Path
        LocalPath
        LocalLabel
        Closest
        Target
        Connector
        Entry
        Exit
        Label
        Data = []
        Geometry = []
        ChannelLabel = ""
        Clickable = false
        PickEnabled = true
        ShowLabels = true
    end
    methods
        function obj=EncounterOverlay(parent,options)
            if nargin<2, options=struct(); end
            color=[.45 .94 .65]; prefix="msp-encounter";
            if isfield(options,'Color'), color=options.Color; end
            if isfield(options,'TagPrefix'), prefix=string(options.TagPrefix); end
            if isfield(options,'ChannelLabel'), obj.ChannelLabel=string(options.ChannelLabel); end
            if isfield(options,'Clickable'), obj.Clickable=logical(options.Clickable); end
            if isfield(options,'ShowLabels'), obj.ShowLabels=logical(options.ShowLabels); end
            obj.Group=hgtransform('Parent',parent,'Tag',prefix+"-preview",'Visible','off');
            obj.Path=line('Parent',obj.Group,'XData',nan,'YData',nan,'ZData',nan, ...
                'Color',color*.8,'LineWidth',1.5,'Tag',prefix+"-path", ...
                'HitTest','off','PickableParts','none');
            obj.LocalPath=line('Parent',obj.Group,'XData',nan,'YData',nan,'ZData',nan, ...
                'Color',color,'LineWidth',1.8,'LineStyle','--', ...
                'Tag',prefix+"-local-path",'HitTest','off','PickableParts','none');
            obj.LocalLabel=text('Parent',obj.Group,'Position',[0 0 0],'String','', ...
                'Color',color,'FontSize',11,'VerticalAlignment','top','Interpreter','none', ...
                'Tag',prefix+"-local-label",'HitTest','off','PickableParts','none');
            obj.Closest=obj.marker('diamond',color,9,prefix+"-closest");
            obj.Target=obj.marker('o',color,17,prefix+"-target");
            obj.Entry=obj.marker('>',color,7,prefix+"-entry");
            obj.Exit=obj.marker('<',color,7,prefix+"-exit");
            obj.Connector=line('Parent',obj.Group,'XData',nan,'YData',nan,'ZData',nan, ...
                'Color',color,'LineStyle',':','Tag',prefix+"-separation", ...
                'HitTest','off','PickableParts','none');
            obj.Label=text('Parent',obj.Group,'Position',[0 0 0],'String','', ...
                'Color',color,'FontSize',11,'VerticalAlignment','bottom','Interpreter','none', ...
                'Tag',prefix+"-label",'HitTest','off','PickableParts','none');
        end

        function setEncounter(obj,data,geometry)
            if nargin<3, geometry=[]; end
            % Background forecasts supply the geometry from this exact
            % encounter. Standalone callers retain lazy computation.
            obj.Data=data; obj.Geometry=geometry;
            % A replacement forecast is not pickable until its matching
            % geometry and time bounds have been published together.
            obj.LocalPath.UserData=[]; obj.LocalPath.HitTest='off'; obj.LocalPath.PickableParts='none';
            if isempty(data)
                obj.Group.Visible='off';
                for item=[obj.Path obj.LocalPath obj.Closest obj.Target obj.Connector obj.Entry obj.Exit]
                    set(item,'XData',nan,'YData',nan,'ZData',nan);
                end
                obj.Label.String=''; obj.LocalLabel.String='';
                obj.LocalPath.UserData=[]; obj.LocalPath.HitTest='off'; obj.LocalPath.PickableParts='none';
            end
        end

        function points=update(obj,snapshot)
            points=zeros(3,0);
            if isempty(obj.Data), return; end
            data=obj.Data; closest=data.Closest;
            if ~closest.Valid, obj.Group.Visible='off'; return; end
            radius=snapshot.World.Radius; epoch=snapshot.State.t;
            if isempty(obj.Geometry)
                obj.Geometry=msp.EncounterGeometry.build(snapshot.World,data);
            end
            obj.Group.Visible='on';
            craft=closest.Position(:)/radius; target=closest.TargetPosition(:)/radius;
            obj.put(obj.Closest,craft); obj.put(obj.Target,target);
            obj.put(obj.Connector,[craft target]);
            obj.putEvent(obj.Entry,data.Entry,radius);
            obj.putEvent(obj.Exit,data.Exit,radius);
            path=obj.Geometry.Positions/radius;
            obj.put(obj.Path,path);
            % The dashed copy follows the actual target's current location.
            % Remove its moving future centre at every trajectory sample;
            % translating the entire inertial path once would distort it.
            if isfield(snapshot,'Celestial') && ~isempty(snapshot.Celestial)
                regions=msp.ReferenceFrame.regions(snapshot.World,epoch,snapshot.Celestial);
            else
                regions=msp.ReferenceFrame.regions(snapshot.World,epoch);
            end
            region=regions(string({regions.Id})==data.TargetId);
            local=(region.Center+obj.Geometry.RelativePositions)/radius;
            obj.put(obj.LocalPath,local);
            if obj.Clickable && isfield(data,'RouteIndex')
                minimum=max(epoch,data.PickMinEpoch); maximum=data.PickMaxEpoch;
                if ~obj.PickEnabled, maximum=-Inf; end
                obj.LocalPath.UserData=struct('Kind',"encounter-route",'Channel',data.PickChannel, ...
                    'TargetId',data.TargetId,'Times',obj.Geometry.Times, ...
                    'PhysicalPositions',obj.Geometry.Positions,'RouteIndex',data.RouteIndex, ...
                    'MinEpoch',minimum,'MaxEpoch',maximum,'SourceEpoch',data.SourceEpoch);
                selectable=numel(obj.Geometry.Times)>1 && maximum>minimum && ...
                    obj.Geometry.Times(1)<maximum && obj.Geometry.Times(end)>minimum;
                if selectable
                    obj.LocalPath.HitTest='on'; obj.LocalPath.PickableParts='all';
                else
                    obj.LocalPath.HitTest='off'; obj.LocalPath.PickableParts='none';
                end
            end
            if isempty(local)
                obj.LocalLabel.String='';
            else
                obj.LocalLabel.Position=(region.Center+closest.RelativePosition)'/radius;
                obj.LocalLabel.String="  "+obj.ChannelLabel+data.TargetName+"交会轨迹";
            end
            kind="最近接近";
            if data.HasEncounter && closest.IsPeriapsis, kind="近点"; end
            obj.Label.Position=craft';
            obj.Label.String=sprintf('  %s%s %.1f km · T%+.0f s\n  空心圆：目标同期位置', ...
                obj.ChannelLabel+data.TargetName,kind,closest.Altitude/1000,closest.Time-epoch);
            if ~obj.ShowLabels, obj.Label.String=''; obj.LocalLabel.String=''; end
            points=[path local craft target];
            points=points(:,all(isfinite(points),1));
        end

        function [epoch,hit,routeIndex,distance]=pickRoute(obj,mouse,camera,viewport,now,maxPixels)
            % Native dashed lines often hand a click in a gap to the axes.
            % Pick against the displayed polyline rather than requiring the
            % platform hit object to be this exact graphics handle.
            if nargin<6, maxPixels=12; end
            epoch=NaN; hit=false; routeIndex=0; distance=Inf;
            if ~obj.Clickable || ~obj.PickEnabled || ~isgraphics(obj.Group) || ...
                    ~strcmp(obj.Group.Visible,'on') || ~isgraphics(obj.LocalPath) || ...
                    ~strcmp(obj.LocalPath.Visible,'on')
                return;
            end
            data=obj.LocalPath.UserData;
            required={'Kind','Times','MinEpoch','MaxEpoch','RouteIndex'};
            if ~isstruct(data) || ~isscalar(data) || ~all(isfield(data,required)) || ...
                    string(data.Kind)~="encounter-route"
                return;
            end
            points=[obj.LocalPath.XData;obj.LocalPath.YData;obj.LocalPath.ZData];
            [epoch,~,hit,distance]=msp.OrbitPicking.pickBounded(points,data.Times,mouse,camera,viewport, ...
                max(now+.01,data.MinEpoch+.01),data.MaxEpoch-.01,maxPixels);
            if hit, routeIndex=data.RouteIndex; end
        end

        function delete(obj)
            if ~isempty(obj.Group) && isgraphics(obj.Group), delete(obj.Group); end
        end

        function setPickEnabled(obj,enabled)
            obj.PickEnabled=logical(enabled);
            if ~obj.PickEnabled
                % Invalidate native hits immediately, including the interval
                % before a deferred forecast publishes its replacement.
                obj.LocalPath.HitTest='off'; obj.LocalPath.PickableParts='none';
            end
        end
    end
    methods (Access=private)
        function item=marker(obj,shape,color,size,tag)
            item=line('Parent',obj.Group,'XData',nan,'YData',nan,'ZData',nan, ...
                'LineStyle','none','Marker',shape,'MarkerSize',size,'Color',color, ...
                'LineWidth',1.5,'Tag',tag,'HitTest','off','PickableParts','none');
        end
    end
    methods (Static,Access=private)
        function put(item,points)
            if isempty(points), points=nan(3,1); end
            set(item,'XData',points(1,:),'YData',points(2,:),'ZData',points(3,:));
        end
        function putEvent(item,event,radius)
            points=nan(3,1);
            if event.Valid, points=event.Position(:)/radius; end
            msp.EncounterOverlay.put(item,points);
        end
    end
end
