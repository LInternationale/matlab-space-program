classdef MapCompanions < handle
    % Distant discs in the map's existing background axes. The foreground
    % retains its local depth buffer and can occult a partially visible disc.
    properties (Access=private)
        Axes
        Group
        Hud
        Insets = {}
        Light
        Bodies = struct([])
        Items = struct([])
        Active = []
    end

    methods
        function obj=MapCompanions(ax,light,mapGroup)
            obj.Axes=ax; obj.Light=light;
            obj.Hud=hggroup('Parent',mapGroup,'Visible','off','Tag','msp-map-directions');
            obj.Group=hggroup('Parent',ax,'Visible','off','Tag','msp-map-companions');
        end

        function configure(obj,world)
            delete(obj.Group.Children); delete(obj.Hud.Children);
            obj.hide(); obj.Items=struct([]); obj.Bodies=struct([]); obj.Active=[];
            if ~isfield(world,'System') || ~isfield(world.System,'Metadata'), return; end
            metadata=world.System.Metadata;
            if isfield(metadata,'CloseMapCompanions') && isequal(metadata.CloseMapCompanions,true)
                obj.Bodies=world.System.Bodies;
                obj.Items=repmat(struct('Frame',[],'Pointer',[],'Arrow',[],'Daylight',[]),size(obj.Bodies));
            end
        end

        function setInsets(obj,varargin)
            obj.Insets=varargin;
        end

        function hide(obj)
            if strcmp(obj.Group.Visible,'on'), obj.Group.Visible='off'; obj.Hud.Visible='off'; end
        end

        function update(obj,snapshot,focus,camera,target,basis,angle,viewport)
            if isempty(obj.Bodies) || focus=="system" || any(viewport<2)
                obj.hide(); return;
            end
            states=snapshot.Celestial; ids=string({states.Id});
            home=find(ids==snapshot.World.BodyId,1);
            if isempty(home), obj.hide(); return; end
            centers=([states.Position]-states(home).Position)/snapshot.World.Radius;
            radii=[states.Radius]/snapshot.World.Radius;
            [separation,near]=min(vecnorm(centers-target(:))./radii);
            [found,index]=ismember(ids,string({obj.Bodies.Id}));
            if ~all(found), obj.hide(); return; end
            bodies=obj.Bodies(index);
            kinds=string({bodies.Kind}); parents=string({bodies.ParentId});
            paired=(kinds=="moon" & parents==ids(near)) | (kinds(near)=="moon" & ids==parents(near));
            closeRange=max([40*radii(near),2*vecnorm(centers(:,paired)-centers(:,near))]);
            if separation>4 || norm(camera(:)-centers(:,near))>closeRange
                obj.hide(); return;
            end
            selected=kinds=="star" | paired;
            selected(near)=false;
            indices=find(selected);
            for k=reshape(setdiff(obj.Active,index(indices)),1,[])
                obj.Items(k).Frame.Visible='off'; obj.Items(k).Pointer.Visible='off';
            end
            obj.Active=index(indices);
            if isempty(indices), obj.hide(); return; end

            % Camera-local axes look along -Z. Logarithmic display distances
            % preserve ordering across the Earth-Moon and Earth-Sun scales.
            rays=basis*(centers-camera(:)); ranges=vecnorm(rays);
            unit=rays./max(ranges,eps); halfAngles=asin(min(1,radii./max(ranges,eps)));
            displayRanges=2+log1p(ranges);
            limit=2*max(displayRanges);
            set(obj.Axes,'XLim',[-limit limit],'YLim',[-limit limit],'ZLim',[-limit limit], ...
                'CameraPosition',[0 0 0],'CameraTarget',[0 0 -1],'CameraUpVector',[0 1 0],'CameraViewAngle',angle);
            star=find(kinds=="star",1);
            if ~isempty(star) && star~=near
                set(obj.Light,'Style','infinite','Position',(basis*(centers(:,star)-centers(:,near)))');
            end
            focal=viewport(2)/(2*tand(angle/2));
            hudDepth=.08*norm(target-camera);
            placed=zeros(2,0); inset=obj.insetBounds(viewport);
            for k=indices
                item=index(k);
                if isempty(obj.Items(item).Frame), obj.createItem(item); end
                graphic=obj.Items(item);
                depth=-rays(3,k); uv=rays(1:2,k);
                radius=radii(k);
                inside=depth>0 && all(abs(uv)*focal <= viewport(:)/2*depth+focal*radius);
                if inside && ~isempty(inset)
                    screen=uv*focal/depth; disc=focal*radius/depth;
                    inside=~all(screen-disc>=inset(:,1) & screen+disc<=inset(:,2));
                end
                angles=acos(min(1,max(-1,unit(:,k)'*unit)));
                hidden=any(ranges<ranges(k) & angles+halfAngles(k)<=halfAngles);
                if inside && ~hidden
                    if ~isempty(graphic.Daylight)
                        graphic.Daylight.update(states(k).BodyToInertial'*(centers(:,star)-centers(:,k)),radius);
                    end
                    center=displayRanges(k)*unit(:,k);
                    minPixels=1.5; if kinds(k)=="star", minPixels=3; end
                    sizeOnSky=displayRanges(k)*max(radius/ranges(k),minPixels/focal);
                    graphic.Pointer.Visible='off';
                    matrix=eye(4); matrix(1:3,1:3)=sizeOnSky*basis*states(k).BodyToInertial;
                    matrix(1:3,4)=center;
                    set(graphic.Frame,'Matrix',matrix,'Visible','on');
                else
                    graphic.Frame.Visible='off';
                    if norm(uv)<1e-10*ranges(k), uv=[0;-1]; end
                    dir=uv/norm(uv);
                    edge=obj.edgePoint(dir,viewport,placed,inset);
                    placed(:,end+1)=edge; %#ok<AGROW>
                    pixel=hudDepth/focal;
                    matrix=eye(4); matrix(1:3,1:3)=pixel*basis';
                    matrix(1:3,4)=camera(:)+basis'*[pixel*edge;-hudDepth];
                    set(graphic.Pointer,'Matrix',matrix,'Visible','on');
                    normal=[-dir(2);dir(1)];
                    triangle=[7*dir,-5*dir+4*normal,-5*dir-4*normal];
                    set(graphic.Arrow,'Vertices',[triangle' zeros(3,1)]);
                end
            end
            obj.Hud.Visible='on';
            obj.Group.Visible='on';
        end

        function delete(obj)
            if isgraphics(obj.Group), delete(obj.Group); end
            if isgraphics(obj.Hud), delete(obj.Hud); end
        end
    end

    methods (Access=private)
        function inset=insetBounds(obj,viewport)
            inset=[];
            ax=ancestor(obj.Hud,'axes');
            for j=1:numel(obj.Insets)
                panel=obj.Insets{j};
                if ~isgraphics(panel) || strcmp(panel.Visible,'off'), continue; end
                bounds=getpixelposition(ax,true); rect=getpixelposition(panel,true);
                low=rect(1:2)'-bounds(1:2)'-viewport(:)/2;
                high=low+rect(3:4)';
                if isempty(inset), inset=[low high];
                else, inset=[min(inset(:,1),low),max(inset(:,2),high)]; end
            end
        end
    end

    methods (Static,Access=private)
        function edge=edgePoint(dir,viewport,placed,inset)
            % Intersect the bearing with the visible map perimeter, including
            % the cutout for the flight monitor in the lower right corner.
            half=max(1,viewport(:)/2-14);
            distance=1/max(abs(dir)./half);
            if ~isempty(inset)
                low=inset(:,1)-14; high=inset(:,2)+14;
                parallel=abs(dir)<1e-12;
                if ~any(parallel & (low>0 | high<0))
                    t=sort([low(~parallel), high(~parallel)]./dir(~parallel),2);
                    enter=max(t(:,1)); leave=min(t(:,2));
                    if enter>0 && enter<=leave, distance=min(distance,enter); end
                end
            end
            edge=dir*distance;
            if any(vecnorm(placed-edge)<25)
                [~,side]=max(abs(dir)./half); along=3-side;
                edge(along)=edge(along)-sign(edge(along)+(edge(along)==0))*25;
            end
        end

    end

    methods (Access=private)
        function createItem(obj,k)
            body=obj.Bodies(k);
            frame=hgtransform('Parent',obj.Group,'Tag',char("msp-map-companion-"+body.Id));
            rgb=msp.WorldSurface.texture(body.Surface,true);
            % Even Earth subtends only a few dozen pixels in a lunar close-up.
            rows=round(linspace(1,size(rgb,1),min(129,size(rgb,1))));
            cols=round(linspace(1,size(rgb,2),min(257,size(rgb,2))));
            [x,y,z]=sphere(24);
            lighting='gouraud'; if body.Kind=="star", lighting='none'; end
            mesh=surface('Parent',frame,'XData',x,'YData',y,'ZData',z,'FaceColor','texturemap', ...
                'CData',rgb(rows,cols,:),'EdgeColor','none','FaceLighting',lighting, ...
                'AmbientStrength',.65,'HitTest','off','PickableParts','none');
            daylight=[];
            if body.Kind~="star" && any(string({obj.Bodies.Kind})=="star")
                daylight=msp.MapDaylight(mesh,body.Atmosphere.Height>0);
            end
            pointer=hgtransform('Parent',obj.Hud,'Visible','off','Tag',char("msp-map-direction-"+body.Id));
            arrow=patch('Parent',pointer,'Vertices',zeros(3),'Faces',[1 2 3], ...
                'FaceColor',body.Color(:)','FaceLighting','none','EdgeColor','none', ...
                'HitTest','off','PickableParts','none');
            obj.Items(k)=struct('Frame',frame,'Pointer',pointer,'Arrow',arrow,'Daylight',daylight);
        end
    end
end
