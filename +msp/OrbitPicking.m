classdef OrbitPicking
    %ORBITPICKING Pick a chronological coast in native axes screen pixels.
    % Camera and viewport are immutable plain data, so a node gesture can
    % retain its original orbit while its maneuver preview is regenerated.
    methods (Static)
        function [epoch,position,hit,distance] = pick(points,times,mouse,camera,viewport,minEpoch,maxPixels)
            if nargin<7, maxPixels=12; end
            epoch=nan; position=nan(3,1); hit=false; distance=inf;
            if size(points,1)~=3 || size(points,2)~=numel(times) || numel(times)<2 || ...
                    numel(mouse)~=2 || any(~isfinite(mouse(:))) || numel(viewport)~=4 || ...
                    any(~isfinite(viewport)) || any(viewport(3:4)<=0) || ...
                    ~isscalar(minEpoch) || ~isfinite(minEpoch) || ~isscalar(maxPixels) || ...
                    isnan(maxPixels) || maxPixels<0
                return;
            end
            times=times(:)'; mouse=mouse(:);
            [pixels,depth]=msp.OrbitPicking.project(points,camera,viewport);
            bestEpoch=inf;
            for k=1:numel(times)-1
                if any(~isfinite([points(:,k);points(:,k+1);times(k);times(k+1)])) || ...
                        times(k+1)<=times(k) || times(k+1)<=minEpoch || ...
                        depth(k)<=1e-9 || depth(k+1)<=1e-9
                    continue;
                end
                % Clip the segment to the allowed future before finding its
                % nearest point, rather than rejecting an entire crossing.
                first=max(0,(minEpoch-times(k))/(times(k+1)-times(k)));
                start=points(:,k)+first*(points(:,k+1)-points(:,k));
                [startPixel,startDepth]=msp.OrbitPicking.project(start,camera,viewport);
                edge=pixels(:,k+1)-startPixel;
                denominator=dot(edge,edge);
                if denominator<1e-12, fraction=0;
                else, fraction=max(0,min(1,dot(mouse-startPixel,edge)/denominator)); end
                candidateDistance=norm(mouse-startPixel-fraction*edge);
                % Perspective interpolation in image space is not linear
                % along the 3-D segment (or its associated elapsed time).
                ratio=fraction*startDepth/((1-fraction)*depth(k+1)+fraction*startDepth);
                ratio=first+(1-first)*ratio;
                candidateEpoch=times(k)+ratio*(times(k+1)-times(k));
                if candidateDistance<distance-1e-8 || ...
                        (abs(candidateDistance-distance)<=1e-8 && candidateEpoch<bestEpoch)
                    distance=candidateDistance; bestEpoch=candidateEpoch;
                    epoch=candidateEpoch;
                    position=points(:,k)+ratio*(points(:,k+1)-points(:,k));
                end
            end
            hit=isfinite(epoch) && epoch>=minEpoch && distance<=maxPixels;
            if ~hit, epoch=nan; position=nan(3,1); end
        end

        function [epoch,position,hit,distance]=pickBounded(points,times,mouse,camera,viewport,minimum,maximum,maxPixels)
            % Clip both ends of a selectable route before hit testing. A
            % local encounter copy can be drawn beyond the insertion range
            % of its queue segment; those visible tails remain unselectable.
            if nargin<8, maxPixels=12; end
            epoch=NaN; position=nan(3,1); hit=false; distance=Inf;
            if ~isnumeric(times) || ~isvector(times) || isempty(times) || ...
                    size(points,1)~=3 || size(points,2)~=numel(times) || ...
                    ~isscalar(minimum) || ~isfinite(minimum) || ...
                    ~isscalar(maximum) || isnan(maximum) || maximum<=minimum
                return;
            end
            times=times(:)';
            if times(1)>maximum, return; end
            if isfinite(maximum) && maximum<times(end)
                index=find(times<=maximum,1,'last');
                if isempty(index) || index>=numel(times), return; end
                width=times(index+1)-times(index);
                if ~isfinite(width) || width<=0, return; end
                fraction=(maximum-times(index))/width;
                endpoint=points(:,index)+fraction*(points(:,index+1)-points(:,index));
                before=times<maximum;
                points=[points(:,before) endpoint]; times=[times(before) maximum];
            end
            [epoch,position,hit,distance]=msp.OrbitPicking.pick(points,times,mouse,camera,viewport,minimum,maxPixels);
        end

        function [origin,direction]=ray(mouse,camera,viewport)
            % Inverse of project for figure-relative pixels. Unlike an
            % axes CurrentPoint value, this ray belongs to the event being
            % handled, including queued or synthetic mouse callbacks.
            origin=nan(3,1); direction=nan(3,1);
            if ~isnumeric(mouse) || numel(mouse)~=2 || any(~isfinite(mouse(:))) || ...
                    ~isnumeric(viewport) || numel(viewport)~=4 || ...
                    any(~isfinite(viewport(:))) || any(viewport(3:4)<=0)
                return;
            end
            eye=camera.Position(:); forward=camera.Target(:)-eye;
            if numel(eye)~=3 || numel(forward)~=3 || any(~isfinite([eye;forward])) || norm(forward)<1e-12
                return;
            end
            forward=forward/norm(forward);
            right=cross(forward,camera.UpVector(:));
            if any(~isfinite(right)) || norm(right)<1e-12 || ...
                    ~isscalar(camera.ViewAngle) || ~isfinite(camera.ViewAngle) || ...
                    camera.ViewAngle<=0 || camera.ViewAngle>=180
                return;
            end
            right=right/norm(right); up=cross(right,forward);
            viewport=viewport(:); focal=viewport(4)/(2*tand(camera.ViewAngle/2));
            offset=(mouse(:)-viewport(1:2)-viewport(3:4)/2)/focal;
            direction=forward+right*offset(1)+up*offset(2);
            direction=direction/norm(direction); origin=eye;
        end

        function [pixels,depth] = project(points,camera,viewport)
            % Figure and axes pixel coordinates both increase upward. The
            % axes use equal data aspect and a manual perspective camera.
            eye=camera.Position(:);
            forward=camera.Target(:)-eye; forward=forward/norm(forward);
            right=cross(forward,camera.UpVector(:)); right=right/norm(right);
            up=cross(right,forward);
            relative=points-eye; depth=forward'*relative;
            focal=viewport(4)/(2*tand(camera.ViewAngle/2));
            pixels=viewport(1:2)'+viewport(3:4)'/2+ ...
                focal*[right'*relative;up'*relative]./depth;
        end
    end
end
