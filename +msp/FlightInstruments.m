classdef FlightInstruments < handle
    %FLIGHTINSTRUMENTS Quaternion-driven forward-looking native attitude ball.
    % The front hemisphere is projected onto body X/Y; body +Z is the nose.
    properties (Access = private)
        Axes
        Palette
        Ball
        Normals
        Mask
        Shade
        SkyMask = []
        GridSize
        Horizon
        LatitudeLines
        LatitudeVectors
        MeridianLines
        MeridianVectors
        DirectionMarkers
        NodeMarker
        NodeBehind
        HeadingLabel
        AttitudeLabel
        ModeLabel
    end

    methods
        function obj = FlightInstruments(ax,designAxes)
            obj.Axes = ax;
            obj.Palette = struct('space',[.025 .044 .072], ...
                'sky',[.10 .34 .51],'ground',[.40 .24 .14], ...
                'primary',[.30 .86 .95],'white',[.88 .93 .96], ...
                'warning',[1 .70 .26],'grid',[.53 .69 .74], ...
                'success',[.55 .95 .52]);
            p = obj.Palette;
            cla(ax);
            if nargin<2 || ~designAxes
                hold(ax,'on'); ax.Visible='off'; ax.Color=p.space;
                ax.DataAspectRatio=[1 1 1]; ax.XLim=[-1.30 1.30];
                ax.YLim=[-1.35 1.4]; ax.ZLim=[-1 1]; view(ax,2);
            end
            disableDefaultInteractivity(ax); ax.Toolbar=[];
            [x,y] = meshgrid(linspace(-1,1,69));
            obj.Mask = x.^2+y.^2<=1; z = sqrt(max(0,1-x.^2-y.^2));
            obj.Normals = [x(:)';y(:)';z(:)'];
            obj.GridSize = size(x); obj.Shade = .55+.45*z;
            obj.Ball = surface('Parent',ax,'XData',x,'YData',y,'ZData',zeros(size(x)), ...
                'CData',repmat(reshape(p.sky,1,1,3),size(x)), ...
                'FaceColor','texturemap','EdgeColor','none', ...
                'AlphaData',double(obj.Mask),'FaceAlpha','texturemap','AlphaDataMapping','none');
            a = linspace(0,2*pi,181);
            line(ax,1.05*cos(a),1.05*sin(a),ones(size(a))*.2, ...
                'Color',[.24 .35 .41],'LineWidth',4);
            line(ax,1.01*cos(a),1.01*sin(a),ones(size(a))*.2, ...
                'Color',p.grid,'LineWidth',.8);
            ticks = nan(3,36*3);
            for k = 1:36
                angle = k*10; inner = 1.06;
                if mod(angle,30)==0, outer=1.16; else, outer=1.11; end
                ticks(:,k*3-2:k*3) = [[inner*sind(angle);inner*cosd(angle);.3], ...
                    [outer*sind(angle);outer*cosd(angle);.3],nan(3,1)];
            end
            line(ax,ticks(1,:),ticks(2,:),ticks(3,:),'Color',p.grid,'LineWidth',.9);
            obj.Horizon = line(ax,nan,nan,nan,'Color',p.white,'LineWidth',1.8);
            obj.LatitudeLines = gobjects(1,4); obj.LatitudeVectors = cell(1,4);
            latitudes = [-60 -30 30 60]; longitude = linspace(-pi,pi,181);
            for k = 1:4
                lat = deg2rad(latitudes(k));
                obj.LatitudeVectors{k} = [cos(lat)*sin(longitude); ...
                    cos(lat)*cos(longitude);ones(size(longitude))*sin(lat)];
                obj.LatitudeLines(k) = line(ax,nan,nan,nan,'Color',p.grid, ...
                    'LineWidth',.7,'LineStyle','--');
            end
            obj.MeridianLines = gobjects(1,4); obj.MeridianVectors = cell(1,4);
            latitude = linspace(-pi/2,pi/2,121);
            for k = 1:4
                lon = (k-1)*pi/2;
                obj.MeridianVectors{k} = [cos(latitude)*sin(lon); ...
                    cos(latitude)*cos(lon);sin(latitude)];
                obj.MeridianLines(k) = line(ax,nan,nan,nan,'Color',p.grid,'LineWidth',.5);
            end
            % Fixed boresight, never confused with the moving velocity symbol.
            line(ax,[-.42 -.19 -.12 0 .12 .19 .42], ...
                [0 0 -.07 .025 -.07 0 0],ones(1,7)*.6, ...
                'Color',p.warning,'LineWidth',2.4);
            patch('Parent',ax,'XData',[-.065 0 .065],'YData',[1.25 1.14 1.25], ...
                'ZData',[.4 .4 .4],'FaceColor',p.warning,'EdgeColor','none');
            names=["prograde","retrograde","radial","antiradial","normal","antinormal"];
            colors=[p.success;p.success;p.primary;p.primary; ...
                .80 .53 1;.80 .53 1];
            obj.DirectionMarkers=gobjects(1,6);
            for k=1:6
                obj.DirectionMarkers(k)=line(ax,nan,nan,nan,'Color',colors(k,:), ...
                    'LineWidth',1.5,'Tag',names(k),'HitTest','off','PickableParts','none');
            end
            obj.NodeMarker=line(ax,nan,nan,nan,'Color',p.warning,'LineWidth',1.8, ...
                'Tag','maneuver','HitTest','off','PickableParts','none');
            obj.NodeBehind=line(ax,nan,nan,nan,'Color',p.warning,'LineWidth',1.8, ...
                'Tag','maneuver-behind','HitTest','off','PickableParts','none');
            obj.HeadingLabel = text(ax,0,1.36,'HDG 000°','Color',p.white,'FontSize',11, ...
                'FontWeight','bold','HorizontalAlignment','center','VerticalAlignment','top');
            obj.AttitudeLabel = text(ax,0,-1.22,'P +90°   R +00°','Color',p.white, ...
                'FontSize',10,'HorizontalAlignment','center','VerticalAlignment','middle');
            obj.ModeLabel = text(ax,0,-1.37,'绿 顺逆 · 蓝 径向 · 紫 法向 · 橙 机动', ...
                'Color',p.grid,'FontSize',7,'HorizontalAlignment','center','VerticalAlignment','bottom');
        end

        function update(obj,snapshot,nodeDirection)
            if nargin<3, nodeDirection=[]; end
            if ~isgraphics(obj.Axes), return; end
            s = snapshot.State; t = snapshot.Telemetry;
            rotation = obj.quaternionMatrix(s.q);
            reference=msp.ReferenceFrame.navigation(snapshot);
            local = msp.WorldSurface.localBasis(reference.Position,reference.World,s.t);
            up = local(:,3);
            horizonToBody = rotation'*local;
            upBody = rotation'*up;
            sky = reshape(upBody'*obj.Normals,obj.GridSize)>=0;
            if ~isequal(sky,obj.SkyMask)
                colors = zeros([obj.GridSize 3]);
                for k = 1:3
                    colors(:,:,k) = (obj.Palette.ground(k)+ ...
                        (obj.Palette.sky(k)-obj.Palette.ground(k))*sky).*obj.Shade;
                end
                obj.Ball.CData = colors;
                obj.SkyMask=sky;
            end
            angle = linspace(-pi,pi,241);
            horizon = horizonToBody*[sin(angle);cos(angle);zeros(size(angle))];
            obj.setProjected(obj.Horizon,horizon);
            for k = 1:4
                obj.setProjected(obj.LatitudeLines(k),horizonToBody*obj.LatitudeVectors{k});
                obj.setProjected(obj.MeridianLines(k),horizonToBody*obj.MeridianVectors{k});
            end
            velocityMode="轨道";
            if norm(reference.Position)-reference.World.Radius < reference.World.AtmosphereHeight
                velocityMode="地表";
            end
            [directions,valid]=msp.NavigationFrame.directions(snapshot);
            for k=1:6
                column=ceil(k/2);
                direction=rotation'*directions(:,column);
                if mod(k,2)==0, direction=-direction; end
                if valid(column) && direction(3)>=0
                    obj.setMarker(obj.DirectionMarkers(k),direction,k);
                else
                    obj.hideMarker(obj.DirectionMarkers(k));
                end
            end
            obj.hideMarker(obj.NodeMarker); obj.hideMarker(obj.NodeBehind);
            if isnumeric(nodeDirection) && isreal(nodeDirection) && numel(nodeDirection)==3 ...
                    && all(isfinite(nodeDirection(:))) && norm(nodeDirection)>1e-9
                target=rotation'*nodeDirection(:)/norm(nodeDirection);
                if target(3)>=0
                    obj.setMarker(obj.NodeMarker,target,7);
                else
                    % A separate rim arrow says the node is behind the
                    % pilot. Do not mirror its diamond onto the front half.
                    radial=target(1:2);
                    if norm(radial)<1e-9, radial=[0;-1]; end
                    radial=radial/norm(radial); tangent=[-radial(2);radial(1)];
                    arrow=[.86*radial+.05*tangent,.98*radial,.86*radial-.05*tangent];
                    set(obj.NodeBehind,'XData',arrow(1,:),'YData',arrow(2,:), ...
                        'ZData',ones(1,3)*.8);
                end
            end
            obj.HeadingLabel.String = sprintf('%s · HDG %03.0f°',velocityMode,mod(t.headingDeg,360));
            obj.AttitudeLabel.String = sprintf('P %+03.0f°    R %+03.0f°',t.pitchDeg,t.rollDeg);
        end
    end

    methods (Static, Access = private)
        function setMarker(handle,direction,kind)
            circle=linspace(0,2*pi,25);
            switch kind
                case 1 % Prograde: ring with three outward ticks.
                    x=[.06*cos(circle),nan,-.12,-.06,nan,.06,.12,nan,0,0];
                    y=[.06*sin(circle),nan,0,0,nan,0,0,nan,.06,.12];
                case 2 % Retrograde: crossed ring.
                    x=[.06*cos(circle),nan,-.04,.04,nan,-.04,.04];
                    y=[.06*sin(circle),nan,-.04,.04,nan,.04,-.04];
                case 3 % Radial-out: open diamond and four outer ticks.
                    x=[0,.07,0,-.07,0,nan,-.12,-.07,nan,.07,.12,nan,0,0,nan,0,0];
                    y=[.07,0,-.07,0,.07,nan,0,0,nan,0,0,nan,.07,.12,nan,-.07,-.12];
                case 4 % Radial-in: crossed diamond.
                    x=[0,.07,0,-.07,0,nan,-.035,.035,nan,-.035,.035];
                    y=[.07,0,-.07,0,.07,nan,-.035,.035,nan,.035,-.035];
                case 5 % Normal: upright triangle.
                    x=[0,.075,-.075,0,nan,0,0];
                    y=[.09,-.06,-.06,.09,nan,-.06,-.12];
                case 6 % Anti-normal: inverted triangle.
                    x=[0,.075,-.075,0,nan,0,0];
                    y=[-.09,.06,.06,-.09,nan,.06,.12];
                otherwise % Maneuver: diamond plus a central cross.
                    x=[0,.085,0,-.085,0,nan,-.025,.025,nan,0,0];
                    y=[.085,0,-.085,0,.085,nan,0,0,nan,-.025,.025];
            end
            x=x+direction(1); y=y+direction(2);
            outside=x.^2+y.^2>1;
            x(outside)=nan; y(outside)=nan;
            set(handle,'XData',x,'YData',y,'ZData',ones(size(x))*.7);
        end

        function hideMarker(handle)
            set(handle,'XData',nan,'YData',nan,'ZData',nan);
        end

        function setProjected(handle,points)
            behind = points(3,:)<0;
            points(:,behind) = nan;
            set(handle,'XData',points(1,:),'YData',points(2,:), ...
                'ZData',ones(1,size(points,2))*.3);
        end

        function rotation = quaternionMatrix(q)
            q=q(:); q=q/max(norm(q),eps); w=q(1); x=q(2); y=q(3); z=q(4);
            rotation = [1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y); ...
                2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x); ...
                2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)];
        end
    end
end
