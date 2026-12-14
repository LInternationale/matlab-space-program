classdef CelestialRenderer < handle
    %CELESTIALRENDERER Persistent celestial meshes in one home-centred scale.
    % States come from the simulation snapshot. Time-directed guide arcs use
    % the world's actual ephemeris and refresh infrequently in map mode only.
    properties (Access=private)
        MapParent
        FlightAxes
        Definition = []
        HomeId = ""
        Entries = struct([])
        States = struct([])
        HomePosition = zeros(3,1)
        Scale = 1
        Vertices
        GridSize
        Time = 0
        MapOrbits = struct()
        TrackEpoch = -inf
        TrackRevision = 0
        Regions = struct([])
        ReferenceId = ""
        ApparentSizeRendering = false
    end

    methods
        function obj=CelestialRenderer(mapParent,flightAxes)
            obj.MapParent=mapParent; obj.FlightAxes=flightAxes;
            [x,y,z]=sphere(40);
            obj.Vertices=[x(:)';y(:)';z(:)']; obj.GridSize=size(x);
        end

        function [changed,homeTexture]=sync(obj,snapshot)
            world=snapshot.World; homeTexture=[];
            valid=isfield(world,'System') && isfield(world,'BodyId') && ...
                isfield(snapshot,'Celestial') && ~isempty(snapshot.Celestial);
            if valid
                definition=world.System; homeId=string(world.BodyId);
            else
                definition=[]; homeId="";
            end
            changed=~isequaln(obj.Definition,definition) || obj.HomeId~=homeId;
            obj.Scale=world.Radius;
            obj.Time=snapshot.State.t;
            if changed
                obj.clear(); obj.Definition=definition; obj.HomeId=homeId;
                obj.ApparentSizeRendering=valid && isfield(definition,'Metadata') && ...
                    isfield(definition.Metadata,'ApparentSizeRendering') && ...
                    isequal(definition.Metadata.ApparentSizeRendering,true);
                if valid
                    obj.MapOrbits=msp.MapOrbitTable.load(definition);
                    bodies=definition.Bodies;
                    hasStar=any(string({bodies.Kind})=="star");
                    home=find(string({bodies.Id})==homeId,1);
                    if ~isempty(home), homeTexture=msp.WorldSurface.texture(bodies(home).Surface,true); end
                    for k=1:numel(bodies)
                        entry=obj.createBody(bodies(k),hasStar);
                        if k==1
                            % MATLAB rejects indexed assignment into a
                            % fieldless struct property, even at index one.
                            obj.Entries=entry;
                        else
                            obj.Entries(k)=entry;
                        end
                    end
                else
                    homeTexture=msp.WorldSurface.texture();
                end
            end
            if valid
                obj.States=snapshot.Celestial;
                home=find(string({obj.States.Id})==homeId,1);
                if isempty(home), obj.HomePosition=zeros(3,1);
                else, obj.HomePosition=obj.States(home).Position(:); end
            else
                obj.States=struct([]); obj.HomePosition=zeros(3,1);
            end
            if valid
                % The renderer consumes the supplied celestial snapshot. A
                % replay or preview may have a different ephemeris provider.
                obj.Regions=msp.ReferenceFrame.regions(world,obj.Time,snapshot.Celestial);
            else
                obj.Regions=struct([]);
            end
            obj.ReferenceId=homeId;
            if isfield(snapshot,'Reference'), obj.ReferenceId=string(snapshot.Reference.Id); end
        end

        function updateMap(obj)
            obj.refreshTracks();
            for k=1:numel(obj.Entries)
                entry=obj.Entries(k);
                if ~isempty(entry.FlightSurface), entry.FlightSurface.Visible='off'; end
                if entry.MapVisible, obj.updateMapBody(k); end
            end
        end

        function setMapView(obj,camera,forward,right,up,angle,viewport)
            if isempty(obj.Entries) || any(viewport<2), return; end
            % Match the orbit picker's perspective projection. Expand the
            % viewport by the largest marker/label to preserve edge picks.
            focal=viewport(2)/(2*tand(angle/2));
            margin=max([obj.Entries.LabelMargin]);
            halfWidth=(viewport(1)/2+margin)/focal;
            halfHeight=(viewport(2)/2+margin)/focal;
            planes=[halfWidth*forward+right;halfWidth*forward-right; ...
                halfHeight*forward+up;halfHeight*forward-up;forward];
            for k=1:numel(obj.Entries)
                entry=obj.Entries(k); state=obj.state(entry.Id);
                if isempty(state), continue; end
                center=(state.Position(:)-obj.HomePosition)/obj.Scale;
                radius=state.Radius/obj.Scale; extent=1.2*radius;
                region=find(string({obj.Regions.Id})==entry.Id,1);
                if ~isempty(region) && isfinite(obj.Regions(region).Radius)
                    extent=max(extent,obj.Regions(region).Radius/obj.Scale);
                end
                % Enclose the mesh, SOI, label anchor and every guide vertex.
                % A group is outside only if its entire box misses one plane.
                low=min(center-extent,entry.TrackMin); high=max(center+extent,entry.TrackMax);
                boxCenter=(low+high)/2-camera(:); boxRadius=(high-low)/2;
                visible=all(planes*boxCenter+abs(planes)*boxRadius>=0);
                if ~visible
                    if entry.MapVisible
                        entry.Group.Visible='off'; obj.Entries(k).MapVisible=false;
                    end
                    continue;
                end
                meshVisible=true;
                if obj.ApparentSizeRendering && ~isempty(entry.MapSurface)
                    % Upper bound on projected diameter, including oblique
                    % views. The selectable fixed-size marker stays visible.
                    delta=center-camera(:); depth=forward*delta;
                    if depth>radius
                        offset=hypot(right*delta,up*delta);
                        diameter=2*focal*radius*(1+offset/depth)/(depth-radius);
                        meshVisible=diameter>=.5;
                    end
                end
                meshChanged=entry.MeshVisible~=meshVisible;
                obj.Entries(k).MeshVisible=meshVisible;
                if meshChanged && ~meshVisible, entry.MapSurface.Visible='off'; end
                if ~entry.MapVisible || (meshChanged && meshVisible)
                    obj.updateMapBody(k);
                end
                if ~entry.MapVisible
                    entry.Group.Visible='on'; obj.Entries(k).MapVisible=true;
                end
            end
        end

        function [extent,nearRange]=flightExtent(obj,craftPosition,basis,hiddenBody,camera)
            if nargin<4, hiddenBody=""; end
            if nargin<5, camera=zeros(3,1); end
            extent=0; nearRange=inf;
            for k=1:numel(obj.Entries)
                entry=obj.Entries(k); state=obj.state(entry.Id);
                if isempty(state) || isempty(entry.FlightSurface) || entry.Id==hiddenBody, continue; end
                center=basis'*(state.Position(:)-obj.HomePosition-craftPosition(:))/obj.Scale;
                radius=state.Radius/obj.Scale;
                extent=max(extent,max(abs(center))+radius);
                nearRange=min(nearRange,max(0,norm(center-camera(:))-radius));
            end
        end

        function extent=updateFlight(obj,craftPosition,basis,camera,compressionLimit,hiddenBody)
            if nargin<6, hiddenBody=""; end
            extent=0;
            angularRadiusLimit=0;
            if obj.ApparentSizeRendering
                % Bound the largest projected width anywhere in the visible
                % frustum, including its corners. Half a logical pixel also
                % leaves room for a 2x high-density display. Yaw and pitch
                % never enter the criterion.
                viewport=getpixelposition(obj.FlightAxes);
                if all(viewport(3:4)>1)
                    halfFov=tand(obj.FlightAxes.CameraViewAngle/2);
                    focal=max(viewport(3:4))/(2*halfFov);
                    cornerSlope=halfFov*hypot(viewport(3),viewport(4))/min(viewport(3:4));
                    angularRadiusLimit=sin(.25/(focal*(1+cornerSlope^2)));
                end
            end
            for k=1:numel(obj.Entries)
                entry=obj.Entries(k); state=obj.state(entry.Id);
                if isempty(state) || isempty(entry.FlightSurface), continue; end
                center=basis'*(state.Position(:)-obj.HomePosition-craftPosition(:))/obj.Scale;
                radius=state.Radius/obj.Scale;
                if entry.Id==hiddenBody || radius<angularRadiusLimit*norm(center-camera(:))
                    if strcmp(entry.FlightSurface.Visible,'on'), entry.FlightSurface.Visible='off'; end
                    continue;
                end
                normals=basis'*state.BodyToInertial*obj.Vertices;
                points=msp.CelestialRenderer.projectSky(center+radius*normals,camera,compressionLimit);
                obj.setMesh(entry.FlightSurface,points);
                set(entry.FlightSurface,'VertexNormals',reshape(normals',[obj.GridSize 3]), ...
                    'VertexNormalsMode','manual');
                if strcmp(entry.FlightSurface.Visible,'off'), entry.FlightSurface.Visible='on'; end
                extent=max(extent,max(abs(points(:))));
            end
        end

        function [center,radius,found]=bodyFocus(obj,id)
            state=obj.state(id); found=~isempty(state);
            center=[0 0 0]; radius=1;
            if found
                center=(state.Position(:)-obj.HomePosition)'/obj.Scale;
                radius=state.Radius/obj.Scale;
            end
        end

        function [center,extent]=systemFrame(obj)
            points=zeros(3,1);
            for k=1:numel(obj.Entries)
                entry=obj.Entries(k); state=obj.state(entry.Id);
                if isempty(state), continue; end
                position=(state.Position(:)-obj.HomePosition)/obj.Scale;
                radius=state.Radius/obj.Scale;
                points=[points position+radius*eye(3) position-radius*eye(3)]; %#ok<AGROW>
                if ~isempty(entry.FuturePath)
                    orbit=entry.FuturePath/obj.Scale;
                    points=[points orbit(:,all(isfinite(orbit),1))]; %#ok<AGROW>
                end
            end
            center=((min(points,[],2)+max(points,[],2))/2)';
            extent=max(1.4,1.1*max(vecnorm(points-center',2,1)));
        end

        function [position,found]=lightPosition(obj)
            position=zeros(3,1); found=false;
            for k=1:numel(obj.Entries)
                if obj.Entries(k).Kind=="star"
                    state=obj.state(obj.Entries(k).Id);
                    if ~isempty(state)
                        position=(state.Position(:)-obj.HomePosition)/obj.Scale;
                        found=true; return;
                    end
                end
            end
        end

        function lighting=homeLighting(obj)
            lighting='gouraud';
            for k=1:numel(obj.Entries)
                if obj.Entries(k).Id==obj.HomeId && obj.Entries(k).Kind=="star"
                    lighting='none'; return;
                end
            end
        end

        function delete(obj)
            obj.clear();
        end
    end

    methods (Static)
        function applyMapLighting(mesh,hasStar)
            if hasStar
                set(mesh,'AmbientStrength',.12,'DiffuseStrength',.91,'SpecularStrength',.015);
            else
                set(mesh,'AmbientStrength',.6,'DiffuseStrength',.55,'SpecularStrength',.9);
            end
        end

        function projected=projectSky(points,camera,compressionLimit)
            % One camera-relative radial mapping is shared by the entire
            % sky. It preserves each vertex ray and monotonic near/far order,
            % unlike independent rescaling of individual celestial bodies.
            % Infinity disables compression for ordinary local scenes.
            if nargin<3, compressionLimit=32; end
            projected=points;
            if isinf(compressionLimit), return; end
            camera=camera(:); relative=points-camera;
            distance=vecnorm(relative,2,1);
            projected=camera+relative./(1+distance/compressionLimit);
        end
    end

    methods (Access=private)
        function updateMapBody(obj,k)
            entry=obj.Entries(k); state=obj.state(entry.Id);
            if isempty(state), return; end
            center=(state.Position(:)-obj.HomePosition)/obj.Scale;
            radius=state.Radius/obj.Scale;
            if ~isempty(entry.MapSurface)
                if entry.MeshVisible
                    points=center+radius*state.BodyToInertial*obj.Vertices;
                    obj.setMesh(entry.MapSurface,points);
                    if ~isempty(entry.Daylight)
                        [star,found]=obj.lightPosition();
                        if found, entry.Daylight.update(state.BodyToInertial'*(star-center),radius); end
                    end
                    entry.MapSurface.Visible='on';
                end
                set(entry.Label,'Position',(center+[0;0;radius*1.2])');
                entry.Label.Visible='on';
            end
            set(entry.Marker,'XData',center(1),'YData',center(2),'ZData',center(3),'Visible','on');
            region=find(string({obj.Regions.Id})==entry.Id,1);
            if ~isempty(region) && isfinite(obj.Regions(region).Radius) && obj.Regions(region).Radius>0
                soi=obj.Regions(region).Radius/obj.Scale;
                angle=linspace(0,2*pi,97); c=soi*cos(angle); s=soi*sin(angle); z=zeros(size(c));
                circles=center+[c nan c nan z;s nan z nan c;z nan s nan s];
                color=entry.Color*.55; width=.65;
                if entry.Id==obj.ReferenceId, color=entry.Color; width=1.2; end
                set(entry.SOI,'XData',circles(1,:),'YData',circles(2,:), ...
                    'ZData',circles(3,:),'Visible','on','Color',color,'LineWidth',width, ...
                    'UserData',struct('BodyId',entry.Id,'Radius',obj.Regions(region).Radius, ...
                    'Active',entry.Id==obj.ReferenceId));
            else
                entry.SOI.Visible='off';
            end
            future=entry.FutureTimes>obj.Time+1e-9;
            if any(future)
                points=[center entry.FuturePath(:,future)/obj.Scale];
                set(entry.Orbit,'XData',points(1,:),'YData',points(2,:), ...
                    'ZData',points(3,:),'Visible','on', ...
                    'UserData',struct('Model',entry.TrackModel,'SourceEpoch',obj.TrackEpoch, ...
                    'Times',[obj.Time entry.FutureTimes(future)],'Revision',obj.TrackRevision, ...
                    'IsPeriodic',entry.FuturePeriodic,'Period',entry.FuturePeriod, ...
                    'ReferenceBodyId',entry.ParentId,'BodyId',entry.Id,'Kind',"celestial-future"));
            else
                set(entry.Orbit,'XData',nan,'YData',nan,'ZData',nan,'Visible','off');
            end
            past=entry.PastTimes<obj.Time;
            recent=entry.FutureTimes>obj.TrackEpoch & entry.FutureTimes<obj.Time;
            path=[entry.PastPath(:,past) entry.FuturePath(:,recent)]/obj.Scale;
            entry.History.update([path center], ...
                [entry.PastTimes(past) entry.FutureTimes(recent) obj.Time],obj.Time,entry.PastDuration);
        end

        function entry=createBody(obj,body,hasStar)
            id=string(body.Id); parentId=string(body.ParentId);
            color=body.Color(:)'; kind=string(body.Kind);
            pickData=struct('Kind',"celestial-body",'BodyId',id);
            group=hggroup('Parent',obj.MapParent);
            map=[]; flight=[]; label=[]; daylight=[];
            if id~=obj.HomeId
                surfaceDefinition=body.Surface;
                if obj.ApparentSizeRendering && isfield(surfaceDefinition,'Fallback') && ...
                        string(surfaceDefinition.Fallback)=="solid" && ...
                        (~isfield(surfaceDefinition,'AlbedoTexture') || strlength(string(surfaceDefinition.AlbedoTexture))==0) && ...
                        (~isfield(surfaceDefinition,'SurfaceMask') || strlength(string(surfaceDefinition.SurfaceMask))==0)
                    % A native RGB face needs no constant 1025x513 texture.
                    material={'FaceColor',reshape(surfaceDefinition.Color,1,3)};
                else
                    material={'FaceColor','texturemap','CData',msp.WorldSurface.texture(surfaceDefinition,true)};
                end
                lighting='gouraud'; if kind=="star", lighting='none'; end
                map=surface('Parent',group,'XData',nan(obj.GridSize), ...
                    'YData',nan(obj.GridSize),'ZData',nan(obj.GridSize), ...
                    material{:},'EdgeColor','none', ...
                    'FaceLighting',lighting,'AmbientStrength',.6,'DiffuseStrength',.55, ...
                    'Tag',char("msp-map-body-"+id),'HitTest','on','PickableParts','all','UserData',pickData);
                msp.CelestialRenderer.applyMapLighting(map,hasStar);
                if hasStar && kind~="star" && strcmp(map.FaceColor,'texturemap')
                    daylight=msp.MapDaylight(map,isfield(body,'Atmosphere') && body.Atmosphere.Height>0);
                end
                flight=surface('Parent',obj.FlightAxes,'XData',nan(obj.GridSize), ...
                    'YData',nan(obj.GridSize),'ZData',nan(obj.GridSize), ...
                    material{:},'EdgeColor','none', ...
                    'FaceLighting',lighting,'AmbientStrength',.6,'DiffuseStrength',.55, ...
                    'Visible','off','Tag',char("msp-flight-body-"+id), ...
                    'HitTest','off','PickableParts','none');
                label=text('Parent',group,'Position',[0 0 0], ...
                    'String',char(body.Name),'Color',color,'FontSize',10, ...
                    'HorizontalAlignment','center','VerticalAlignment','bottom', ...
                    'Interpreter','none','Tag',char("msp-body-label-"+id), ...
                    'HitTest','on','PickableParts','all','UserData',pickData);
            end
            marker=line('Parent',group,'XData',nan,'YData',nan,'ZData',nan, ...
                'LineStyle','none','Marker','o','MarkerSize',4,'Color',color, ...
                'Tag',char("msp-body-marker-"+id),'HitTest','on','PickableParts','all','UserData',pickData);
            soi=line('Parent',group,'XData',nan,'YData',nan,'ZData',nan, ...
                'Color',color*.55,'LineStyle',':','LineWidth',.65, ...
                'Tag',char("msp-body-soi-"+id),'HitTest','off','PickableParts','none');
            orbit=line('Parent',group,'XData',nan,'YData',nan,'ZData',nan, ...
                'Color',color*.65,'LineStyle','-','LineWidth',.8, ...
                'Tag',char("msp-body-orbit-"+id),'HitTest','off','PickableParts','none');
            history=msp.HistoryTrail(group,color,char("msp-body-history-"+id));
            entry=struct('Id',id,'ParentId',parentId,'Kind',kind,'Color',color,'SOI',soi, ...
                'Group',group,'MapVisible',true,'MeshVisible',true,'LabelMargin',max(16,14*strlength(string(body.Name))), ...
                'TrackMin',inf(3,1),'TrackMax',-inf(3,1), ...
                'MapSurface',map,'FlightSurface',flight,'Label',label, ...
                'Marker',marker,'Orbit',orbit,'History',history,'Daylight',daylight, ...
                'FuturePath',zeros(3,0),'FutureTimes',zeros(1,0), ...
                'FuturePeriodic',false,'FuturePeriod',Inf,'TrackModel',"", ...
                'PastPath',zeros(3,0),'PastTimes',zeros(1,0),'PastDuration',120);
        end

        function result=isNBody(obj)
            result=~isempty(obj.Definition) && isfield(obj.Definition,'Dynamics') && ...
                isfield(obj.Definition.Dynamics,'Ephemeris') && ...
                string(obj.Definition.Dynamics.Ephemeris)=="nbody";
        end

        function refreshTracks(obj)
            sampledWorld=~isempty(fieldnames(obj.MapOrbits));
            if obj.Time==obj.TrackEpoch || (~sampledWorld && obj.Time>=obj.TrackEpoch && obj.Time-obj.TrackEpoch<30)
                return;
            end
            if ~obj.supportedEphemeris(), return; end
            ids=string({obj.Definition.Bodies.Id});
            % All guide evaluators share epochs and one celestial system.
            % Cache complete states only for this refresh, including the
            % ephemeris-horizon probes and adaptive midpoint samples.
            epochs=zeros(1,0); samples={}; nbody=obj.isNBody();
            bodies=obj.Definition.Bodies;
            parents=zeros(size(ids)); periods=inf(size(ids));
            for k=1:numel(ids)
                parent=find(ids==bodies(k).ParentId,1);
                if isempty(parent), continue; end
                parents(k)=parent;
                if isfield(bodies,'Metadata') && isfield(bodies(k).Metadata,'MeanOrbitPeriodDays')
                    days=bodies(k).Metadata.MeanOrbitPeriodDays;
                    if isnumeric(days) && isscalar(days) && isfinite(days) && days>0
                        periods(k)=days*86400;
                        continue;
                    end
                end
                state=obj.state(ids(k)); primary=obj.state(ids(parent));
                elements=msp.ManeuverPlanner.elements(state.Position-primary.Position, ...
                    state.Velocity-primary.Velocity,bodies(k).Mu+bodies(parent).Mu,bodies(parent).Radius);
                periods(k)=elements.Period;
            end
            for k=1:numel(obj.Entries)
                parent=parents(k);
                if parent==0, continue; end
                root=parent;
                while parents(root)>0, root=parents(root); end
                duration=periods(k);
                if string(bodies(k).Kind)=="moon" && isfinite(periods(parent))
                    duration=periods(parent);
                end
                if ~isfinite(duration), duration=7200; end
                pastDuration=.1*duration;
                now=obj.Time;
                state=obj.state(ids(k));
                center=state.Position-obj.HomePosition;
                futureTimes=[]; pastTimes=[]; future=[]; past=[];
                model=string(obj.Definition.Dynamics.Ephemeris);
                if isfield(obj.MapOrbits,ids(k))
                    series=obj.MapOrbits.(ids(k));
                    [futureTimes,future]=msp.MapOrbitTable.arc(series,now,now+duration);
                    [pastTimes,past]=msp.MapOrbitTable.arc(series,now-pastDuration,now);
                    if ~isempty(future) && ~isempty(past)
                        shift=center-future(:,1);
                        future=future+shift; past=past+shift; model=string(series.model);
                    end
                end
                if isempty(futureTimes) || isempty(pastTimes)
                    % Keep long display guides off the live N-body integrator.
                    % For worlds without a long ephemeris, continue the
                    % current parent-relative conics through the hierarchy.
                    gridStep=10;
                    if isfield(obj.Definition,'Numerics'), gridStep=obj.Definition.Numerics.EphemerisStepSeconds; end
                    conic=nbody && duration>min(7*86400,65536*gridStep);
                    if conic, model="osculating"; end
                    primary=obj.state(ids(root));
                    evaluate=@(time)relativeState(time,k,root,conic);
                    turns=1;
                    if isfinite(periods(k)), turns=max(1,duration/periods(k)); end
                    count=min(2000,ceil(64*turns));
                    seeds=obj.safeTimes(now+linspace(0,duration,count+1),evaluate);
                    [futureTimes,future]=sampleArc(seeds,evaluate,primary.Position-obj.HomePosition);
                    seeds=fliplr(obj.safeTimes(now-linspace(0,pastDuration,max(25,ceil(count/10)+1)),evaluate));
                    [pastTimes,past]=sampleArc(seeds,evaluate,primary.Position-obj.HomePosition);
                end
                obj.Entries(k).FutureTimes=futureTimes; obj.Entries(k).FuturePath=future;
                obj.Entries(k).PastTimes=pastTimes; obj.Entries(k).PastPath=past;
                obj.Entries(k).FuturePeriodic=model=="kepler" && isfinite(periods(k));
                obj.Entries(k).FuturePeriod=periods(k);
                tracks=[obj.Entries(k).FuturePath obj.Entries(k).PastPath]/obj.Scale;
                if ~isempty(tracks)
                    obj.Entries(k).TrackMin=min(tracks,[],2);
                    obj.Entries(k).TrackMax=max(tracks,[],2);
                else
                    obj.Entries(k).TrackMin=inf(3,1);
                    obj.Entries(k).TrackMax=-inf(3,1);
                end
                obj.Entries(k).PastDuration=pastDuration;
                obj.Entries(k).TrackModel=model;
            end
            obj.TrackEpoch=obj.Time;
            obj.TrackRevision=obj.TrackRevision+1;

            function [ts,path]=sampleArc(seeds,evaluator,origin)
                ts=zeros(1,0); path=zeros(3,0);
                if numel(seeds)<2, return; end
                curve=msp.OrbitCurve.sample(evaluator,seeds,struct('DetectPeriod',false));
                ts=curve.Times; path=curve.Positions+origin;
            end

            function value=relativeState(time,index,rootIndex,useConic)
                if ~useConic
                    value=stateAt(time,index)-stateAt(time,rootIndex);
                    return;
                end
                value=zeros(6,1);
                while index~=rootIndex
                    p=parents(index); child=obj.state(ids(index)); host=obj.state(ids(p));
                    [r,v]=msp.ManeuverPlanner.propagate(child.Position-host.Position, ...
                        child.Velocity-host.Velocity,bodies(index).Mu+bodies(p).Mu,time-now);
                    value=value+[r;v]; index=p;
                end
            end

            function state=stateAt(time,bodyIndex)
                slot=find(epochs==time,1);
                if isempty(slot)
                    if nbody
                        [positions,velocities]=msp.NBodyEphemeris.stateAt(obj.Definition,time);
                    else
                        states=msp.CelestialEphemeris.stateAt(obj.Definition,time);
                        positions=[states.Position]; velocities=[states.Velocity];
                    end
                    slot=numel(epochs)+1; epochs(slot)=time;
                    samples{slot}=[positions;velocities];
                end
                state=samples{slot}(:,bodyIndex);
            end
        end

        function valid=supportedEphemeris(obj)
            % Lightweight rendering fixtures/replays may supply only meshes
            % and current states. Do not invent a dynamics provider for them.
            valid=~isempty(obj.Definition) && isfield(obj.Definition,'Dynamics') && ...
                isfield(obj.Definition.Dynamics,'Ephemeris') && ...
                ismember(string(obj.Definition.Dynamics.Ephemeris),["kepler","nbody"]) && ...
                all(isfield(obj.Definition.Bodies,{'InitialPosition','InitialVelocity','Mu','Rotation'}));
        end

        function times=safeTimes(~,times,evaluate)
            % Query outward from now, retaining the valid side of a future
            % collision or finite ephemeris horizon without stopping a frame.
            last=0;
            for k=1:numel(times)
                try
                    evaluate(times(k)); last=k;
                catch exception
                    if ~ismember(string(exception.identifier), ...
                            ["msp:CelestialCollision","msp:EphemerisHorizon"])
                        rethrow(exception);
                    end
                    break;
                end
            end
            times=times(1:last);
        end

        function value=state(obj,id)
            value=[];
            if isempty(obj.States), return; end
            index=find(string({obj.States.Id})==string(id),1);
            if ~isempty(index), value=obj.States(index); end
        end

        function setMesh(obj,handle,points)
            set(handle,'XData',reshape(points(1,:),obj.GridSize), ...
                'YData',reshape(points(2,:),obj.GridSize), ...
                'ZData',reshape(points(3,:),obj.GridSize));
        end

        function clear(obj)
            for k=1:numel(obj.Entries)
                entry=obj.Entries(k);
                handles={entry.Group,entry.FlightSurface};
                for j=1:numel(handles)
                    if isgraphics(handles{j}), delete(handles{j}); end
                end
                delete(entry.History);
            end
            obj.Entries=struct([]); obj.States=struct([]); obj.MapOrbits=struct();
            obj.TrackEpoch=-inf;
        end
    end
end
