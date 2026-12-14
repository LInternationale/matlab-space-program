classdef ManeuverDrag
    %MANEUVERDRAG Convert a picked 3-D axis drag into one delta-v component.
    % Positions and rays use map coordinates (one unit = one planet radius).
    % The drag capture is immutable, so rebuilding a preview cannot change
    % its reference value. No simulation or graphics objects are required.
    methods (Static)
        function capture = begin(node,axis,component,directionSign,components,rayOrigin,rayDirection,mousePoint,scale)
            capture = [];
            if ~msp.ManeuverDrag.vector(node,3) || ~msp.ManeuverDrag.vector(axis,3) || ...
                    norm(axis)<1e-10 || ~msp.ManeuverDrag.vector(components,3) || ...
                    ~msp.ManeuverDrag.vector(mousePoint,2) || ...
                    ~isscalar(component) || ~ismember(component,1:3) || ...
                    ~isscalar(directionSign) || ~ismember(directionSign,[-1 1]) || ...
                    ~isscalar(scale) || ~isreal(scale) || ~isfinite(scale) || scale<=0
                return;
            end
            axis = axis(:)/norm(axis);
            [parameter,valid] = msp.ManeuverDrag.axisParameter(node,axis,rayOrigin,rayDirection);
            capture = struct('Origin',node(:),'Axis',axis,'Component',component, ...
                'Sign',directionSign,'Components',components(:), ...
                'StartParameter',parameter,'StartMouse',mousePoint(:), ...
                'Scale',scale,'UseScreenDelta',~valid,'ComponentLimit',2000);
        end

        function components = update(capture,rayOrigin,rayDirection,mousePoint)
            components = [];
            if isempty(capture) || ~msp.ManeuverDrag.vector(mousePoint,2), return; end
            if capture.UseScreenDelta
                % A nearly end-on axis has no stable ray/line intersection.
                % Drag upward to increase the picked +/- direction, at a
                % modest fixed sensitivity. Keep this mode for the gesture.
                displacement = .0025*(mousePoint(2)-capture.StartMouse(2));
            else
                [parameter,valid] = msp.ManeuverDrag.axisParameter( ...
                    capture.Origin,capture.Axis,rayOrigin,rayDirection);
                if ~valid, return; end
                displacement = parameter-capture.StartParameter;
            end
            components = capture.Components;
            selected = capture.Component;
            limit=capture.ComponentLimit;
            components(selected) = max(-limit,min(limit,components(selected) + ...
                capture.Sign*capture.Scale*displacement));
        end

        function [parameter,valid] = axisParameter(node,axis,rayOrigin,rayDirection)
            % Closest approach between O+t*d and A+s*u. Reject near-parallel
            % lines instead of amplifying tiny cursor changes by 1/sin^2(a).
            parameter = 0; valid = false;
            if ~msp.ManeuverDrag.vector(node,3) || ~msp.ManeuverDrag.vector(axis,3) || ...
                    ~msp.ManeuverDrag.vector(rayOrigin,3) || ...
                    ~msp.ManeuverDrag.vector(rayDirection,3) || ...
                    norm(axis)<1e-10 || norm(rayDirection)<1e-10
                return;
            end
            u = axis(:)/norm(axis); d = rayDirection(:)/norm(rayDirection);
            cosine = dot(u,d); denominator = 1-cosine^2;
            if denominator<.02, return; end
            offset = rayOrigin(:)-node(:);
            parameter = (dot(u,offset)-cosine*dot(d,offset))/denominator;
            valid = isfinite(parameter);
        end
    end

    methods (Static,Access=private)
        function valid = vector(value,count)
            valid = isnumeric(value) && isreal(value) && isvector(value) && ...
                numel(value)==count && all(isfinite(value(:)));
        end
    end
end
