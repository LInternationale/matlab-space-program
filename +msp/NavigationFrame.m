classdef NavigationFrame
    %NAVIGATIONFRAME Shared velocity-based navigation directions.
    % Columns are prograde, radial-out and normal. Radial-out is perpendicular
    % to prograde, with an outward component, rather than exactly r/|r| on an
    % eccentric orbit. A radial trajectory has no well-defined orbital normal.
    methods (Static)
        function [frame,valid]=basis(position,velocity)
            if ~isnumeric(position) || ~isnumeric(velocity) || ...
                    ~isreal(position) || ~isreal(velocity) || ...
                    numel(position)~=3 || numel(velocity)~=3 || ...
                    any(~isfinite(position(:))) || any(~isfinite(velocity(:)))
                error('msp:InvalidNavigationFrame','Position and velocity must be finite real three-vectors.');
            end
            r=double(position(:)); v=double(velocity(:));
            radius=norm(r); speed=norm(v);
            frame=zeros(3,3); valid=false(1,3);
            if speed>1e-9
                frame(:,1)=v/speed; valid(1)=true;
            end
            if radius>1e-9
                frame(:,2)=r/radius; valid(2)=true;
            end
            if valid(1) && valid(2)
                % Normalize first to avoid overflow and to make the
                % degeneracy threshold independent of orbital scale.
                normal=cross(r/radius,frame(:,1));
                if norm(normal)>1e-10
                    frame(:,3)=normal/norm(normal); valid(3)=true;
                    frame(:,2)=cross(frame(:,1),frame(:,3));
                    frame(:,2)=frame(:,2)/norm(frame(:,2));
                end
            end
        end

        function [frame,valid]=directions(snapshot)
            [reference,velocity]=msp.ReferenceFrame.navigation(snapshot);
            position=reference.Position;
            [frame,valid]=msp.NavigationFrame.basis(position,velocity);
            if norm(velocity)<1
                % Near rest, tiny numerical velocities would swing the
                % prograde and orbital-normal markers arbitrarily.
                frame(:,[1 3])=0; valid([1 3])=false;
                if norm(position)>1e-9
                    frame(:,2)=position/norm(position); valid(2)=true;
                end
            end
        end
    end
end
