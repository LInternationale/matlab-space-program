classdef WorldSurface
    %WORLDSURFACE Body frames and one surface source at every drawing scale.
    % Sample positions are relative to the selected body's centre, in SI.
    % Texture files run north-to-south and -pi-to-pi in longitude; sphere
    % CData runs south-to-north. Classification uses a separate 0/1/2 mask.
    methods (Static)
        function [kind,rgb] = sample(inertialPositions,world,time)
            fixed = msp.WorldSurface.rotation(world,time)'*inertialPositions;
            surface = struct();
            if isfield(world,'Surface'), surface = world.Surface; end
            [kind,rgb] = msp.WorldSurface.sampleFixed(fixed,surface);
        end

        function rotation = rotation(world,time)
            if ~isfield(world,'Rotation')
                angle = world.RotationRate*time;
                rotation = [cos(angle) -sin(angle) 0; ...
                    sin(angle) cos(angle) 0;0 0 1];
                return;
            end
            [initial,omega] = msp.WorldSurface.initialFrame(world);
            speed = norm(omega);
            rotation = initial;
            if speed > 0
                axis = omega/speed; angle = speed*time;
                skew = [0 -axis(3) axis(2);axis(3) 0 -axis(1);-axis(2) axis(1) 0];
                rotation = initial*(eye(3)+sin(angle)*skew+2*sin(angle/2)^2*(skew*skew));
            end
        end

        function rgb = albedo(positions,world,time)
            % The flight mesh needs only color. Keep mask classification
            % for terrain contact and other physical queries.
            if ~isfield(world,'Surface') || ~isfield(world.Surface,'AlbedoTexture') || ...
                    strlength(string(world.Surface.AlbedoTexture))==0
                [~,rgb]=msp.WorldSurface.sample(positions,world,time);
                return;
            end
            fixed=msp.WorldSurface.rotation(world,time)'*positions;
            longitude=atan2(fixed(2,:),fixed(1,:));
            latitude=atan2(fixed(3,:),hypot(fixed(1,:),fixed(2,:)));
            if isfield(world.Surface,'LongitudeOffsetDeg')
                longitude=longitude-deg2rad(world.Surface.LongitudeOffsetDeg);
            end
            pixels=msp.WorldSurface.asset(world.Surface.AlbedoTexture,'albedo');
            rgb=msp.WorldSurface.sampleAlbedo(pixels,longitude,latitude);
        end

        function omega = angularVelocity(world)
            if ~isfield(world,'Rotation')
                omega = [0;0;world.RotationRate];
            else
                [initial,bodyOmega] = msp.WorldSurface.initialFrame(world);
                omega = initial*bodyOmega;
            end
        end

        function basis = localBasis(position,world,time)
            % East/north follow the body's geographic pole, not inertial Z.
            up = position(:)/norm(position);
            frame = msp.WorldSurface.rotation(world,time);
            east = cross(frame(:,3),up);
            if norm(east) < 1e-10
                east = frame(:,2)-dot(frame(:,2),up)*up;
            end
            east = east/norm(east);
            north = cross(up,east);
            basis = [east north up];
        end

        function position = launchPosition(world,time)
            latitude = 0; longitude = 0; altitude = 0;
            if isfield(world,'Launch')
                latitude = world.Launch.LatitudeDeg;
                longitude = world.Launch.LongitudeDeg;
                altitude = world.Launch.Altitude;
            end
            fixed = (world.Radius+altitude)* ...
                [cosd(latitude)*cosd(longitude);cosd(latitude)*sind(longitude);sind(latitude)];
            position = msp.WorldSurface.rotation(world,time)*fixed;
        end

        function [kind,rgb] = sampleFixed(positions,surface)
            if nargin < 2, surface = struct(); end
            direction = positions./max(vecnorm(positions,2,1),eps);
            longitude = atan2(direction(2,:),direction(1,:));
            latitude = asin(max(-1,min(1,direction(3,:))));
            if isfield(surface,'LongitudeOffsetDeg')
                longitude = longitude-deg2rad(surface.LongitudeOffsetDeg);
            end
            % Unspecified surfaces retain the original continuous map.
            fallback = "legacy";
            if isfield(surface,'Fallback'), fallback = string(surface.Fallback); end
            if fallback == "solid"
                color = [.5;.5;.5]; surfaceType = "land";
                if isfield(surface,'Color'), color = surface.Color(:); end
                if isfield(surface,'SurfaceType'), surfaceType = string(surface.SurfaceType); end
                kind = repmat(surfaceType,1,size(positions,2));
                rgb = repmat(color,1,size(positions,2));
            else
                [kind,rgb] = msp.WorldSurface.legacy(longitude,latitude,direction(3,:));
            end
            if isfield(surface,'AlbedoTexture') && strlength(string(surface.AlbedoTexture)) > 0
                albedo = msp.WorldSurface.asset(surface.AlbedoTexture,'albedo');
                rgb = msp.WorldSurface.sampleAlbedo(albedo,longitude,latitude);
            end
            if isfield(surface,'SurfaceMask') && strlength(string(surface.SurfaceMask)) > 0
                mask = msp.WorldSurface.asset(surface.SurfaceMask,'mask');
                idx = msp.WorldSurface.texelIndices(longitude,latitude,size(mask));
                names = ["ocean","land","ice"];
                kind = reshape(names(double(mask(idx))+1),1,[]);
            end
        end

        function colors = texture(surface,packed)
            if nargin < 1, surface = struct(); end
            if nargin < 2, packed = false; end
            if packed && isfield(surface,'AlbedoTexture') && strlength(string(surface.AlbedoTexture))>0
                % Convert only the selected rows and columns to GPU-ready
                % truecolor. No global floating-point XYZ grid is needed.
                albedo=msp.WorldSurface.asset(surface.AlbedoTexture,'albedo');
                [height,width,~]=size(albedo);
                columns=linspace(0,1,min(width,4096)+1);
                if isfield(surface,'LongitudeOffsetDeg')
                    columns=columns-surface.LongitudeOffsetDeg/360;
                end
                columns=1+round(mod(columns,1)*(width-1));
                columns(columns==width)=1;
                rows=round(linspace(height,1,min(height,2048)+1));
                colors=albedo(rows,columns,:);
                return;
            end
            if isfield(surface,'Fallback') && string(surface.Fallback)=="solid" && ...
                    (~isfield(surface,'AlbedoTexture') || strlength(string(surface.AlbedoTexture))==0) && ...
                    (~isfield(surface,'SurfaceMask') || strlength(string(surface.SurfaceMask))==0)
                % All texels have identical RGB. Skip half a million
                % coordinate transforms for each untextured planet.
                color=[.5 .5 .5];
                if isfield(surface,'Color'), color=surface.Color; end
                colors=repmat(reshape(color,1,1,3),513,1025);
                return;
            end
            [longitude,latitude] = meshgrid(linspace(-pi,pi,1025),linspace(-pi/2,pi/2,513));
            directions = [reshape(cos(latitude).*cos(longitude),1,[]); ...
                reshape(cos(latitude).*sin(longitude),1,[]);reshape(sin(latitude),1,[])];
            [~,rgb] = msp.WorldSurface.sampleFixed(directions,surface);
            colors = reshape(rgb',[size(longitude) 3]);
        end

        function clearCache()
            % Called once at world loading, never in the frame loop. A world
            % reload then sees changed files without disk I/O on each sample.
            msp.WorldSurface.asset();
        end
    end

    methods (Static,Access=private)
        function [kind,rgb] = legacy(longitude,latitude,z)
            % The same field is evaluated at every rendering scale. Integer
            % longitude frequencies keep the seam at +/- pi continuous.
            field = sin(3*longitude+.5*cos(4*latitude)) ...
                + .65*cos(5*latitude-2*longitude) ...
                + .28*sin(10*longitude+7*latitude);
            continent = field > .58;
            polar = abs(z) > .93;
            kind = repmat("ocean",1,numel(longitude));
            kind(continent) = "land";
            kind(polar) = "ice";
            ocean = [.055;.20;.30]; land = [.15;.29;.25];
            ice = [.88;.92;.94]*.85;
            rgb = ocean+(land-ocean).*continent;
            rgb(:,polar) = repmat(ice,1,nnz(polar));
        end

        function [rotation,omega] = initialFrame(world)
            q = double(world.Rotation.Quaternion(:));
            omega = double(world.Rotation.AngularVelocity(:));
            if numel(q)~=4 || any(~isfinite(q)) || norm(q)<eps || ...
                    numel(omega)~=3 || any(~isfinite(omega))
                error('msp:InvalidSurfaceFrame','Invalid body rotation.');
            end
            q = q/norm(q); w=q(1); x=q(2); y=q(3); z=q(4);
            rotation = [1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y); ...
                2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x); ...
                2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)];
        end

        function idx = texelIndices(longitude,latitude,dimensions)
            height = dimensions(1); width = dimensions(2);
            u = mod(longitude+pi,2*pi)/(2*pi);
            column = 1+round(u*(width-1));
            % Both seam vertices sample the same meridian. Files may include
            % a duplicate end column; this makes its use deterministic.
            column(column==width) = 1;
            row = 1+round((pi/2-latitude)/pi*(height-1));
            row = min(height,max(1,row));
            idx = row+(column-1)*height;
        end

        function rgb = sampleAlbedo(albedo,longitude,latitude)
            % Bilinear color varies continuously across a moving ground
            % footprint. The independent categorical mask stays nearest-neighbour.
            [height,width,~]=size(albedo);
            x=mod(longitude+pi,2*pi)/(2*pi)*(width-1);
            y=min(height-1,max(0,(pi/2-latitude)/pi*(height-1)));
            x0=floor(x); y0=floor(y);
            x1=mod(x0+1,width-1); y1=min(y0+1,height-1);
            fx=x-x0; fy=y-y0;
            topLeft=1+y0+x0*height; topRight=1+y0+x1*height;
            bottomLeft=1+y1+x0*height; bottomRight=1+y1+x1*height;
            rgb=zeros(3,numel(x));
            for channel=1:3
                offset=(channel-1)*height*width;
                top=(1-fx).*reshape(double(albedo(topLeft+offset)),1,[]) ...
                    +fx.*reshape(double(albedo(topRight+offset)),1,[]);
                bottom=(1-fx).*reshape(double(albedo(bottomLeft+offset)),1,[]) ...
                    +fx.*reshape(double(albedo(bottomRight+offset)),1,[]);
                rgb(channel,:)=(1-fy).*top+fy.*bottom;
            end
            if isinteger(albedo), rgb=rgb/double(intmax(class(albedo))); end
        end

        function value = asset(path,type)
            persistent images
            if isempty(images) || nargin==0
                images = containers.Map('KeyType','char','ValueType','any');
            end
            value = [];
            if nargin==0, return; end
            key = [char(string(path)) '|' type];
            if isKey(images,key), value = images(key); return; end
            try
                [raw,map] = imread(path);
            catch cause
                error('msp:SurfaceResource','Cannot read surface resource %s: %s',path,cause.message);
            end
            if strcmp(type,'mask')
                if ~ismatrix(raw) || ~isempty(map) || any(~ismember(raw(:),[0 1 2]))
                    error('msp:SurfaceResource','Surface mask %s must contain grayscale IDs 0, 1 or 2.',path);
                end
                value = uint8(raw);
            else
                if ~isempty(map)
                    index = double(raw);
                    if isinteger(raw) || islogical(raw), index = index+1; end
                    value = reshape(map(index(:),:),[size(raw) 3]);
                else
                    value = raw;
                end
                if ismatrix(value), value = repmat(value,1,1,3); end
                if size(value,3)~=3 || (isfloat(value) && ...
                        (any(~isfinite(value(:))) || any(value(:)<0 | value(:)>1)))
                    error('msp:SurfaceResource','Albedo %s must be an RGB or grayscale image.',path);
                end
            end
            if size(value,1)<2 || size(value,2)<2
                error('msp:SurfaceResource','Surface image %s must be at least 2 by 2 pixels.',path);
            end
            images(key) = value;
        end
    end
end
