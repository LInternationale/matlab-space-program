classdef Aerodynamics
    %AERODYNAMICS Quasi-steady, lumped aerodynamic loads, in body coordinates.
    % Relative velocity is craft velocity minus co-rotating atmosphere velocity.
    % Forces act at pressure/attachment points, including omega cross lever.
    % This is a game model, not CFD: coefficients and CP offsets are assumed.
    % Drag: https://www1.grc.nasa.gov/beginners-guide-to-aeronautics/drag-equation/
    % Stability: https://www1.grc.nasa.gov/beginners-guide-to-aeronautics/rocket-stability/
    methods (Static)
        function g = geometry(stage,craft,state)
            if nargin<3, state=struct('stage',stage,'fairingJettisoned',true); end
            lengths = [12 6 3];
            pressureOffsets = [-.45 -.20 .35];
            radius = sqrt(craft.Area/pi);
            length = lengths(stage);
            if stage==2 && isfield(craft,'Lander'), length=craft.Lander.Height; end
            g = struct('length',length,'bareLength',length,'radius',radius, ...
                'area',craft.Area,'axialCoefficient',craft.DragCoefficient, ...
                'inertiaPerMass',[length^2/12+radius^2/4; ...
                    length^2/12+radius^2/4;radius^2/2], ...
                'cpOffset',[0;0;pressureOffsets(stage)], ...
                'attachmentOffset',[0;0;2]);
            if msp.PayloadFairing.attached(craft,state)
                f=craft.Fairing;
                g.length=f.Height+10*(stage==1); g.radius=f.Radius;
                g.area=pi*f.Radius^2; g.axialCoefficient=f.DragCoefficient;
                g.cpOffset=[0;0;-.2+.35*(stage==2)];
            end
            % Capsule visual base-to-nose is 3 m. Its lumped COM is 1 m
            % above the heat shield, so nose suspension has a 2 m lever.
        end

        function [force,torque,details] = loads(stage,craft,relativeBody,omega,rho,chuteFraction,state)
            if nargin<7, state=struct('stage',stage,'fairingJettisoned',true); end
            g = msp.Aerodynamics.geometry(stage,craft,state);
            speed = norm(relativeBody);
            if speed > 1e-12
                axial = relativeBody(3)/speed;
            else
                axial = 1;
            end
            sideFraction = max(0,1-axial^2);
            axialCoefficient = g.axialCoefficient;
            if stage == 3
                % A blunt heat shield facing the flow produces more drag
                % than the pointed nose; no Mach/heating model is implied.
                axialCoefficient = .775-.225*axial;
            end
            dragArea = axialCoefficient*g.area*(1-sideFraction) + ...
                .8*(2*g.radius*g.length)*sideFraction;
            bodyVelocity = relativeBody+cross(omega,g.cpOffset);
            bodyForce = -.5*rho*dragArea*norm(bodyVelocity)*bodyVelocity;
            % Distributed aerodynamic rotational damping. Every coefficient
            % is nonnegative, so its power is -sum(damping .* omega.^2).
            damping = .5*rho*g.area*(speed+g.radius*norm(omega))* ...
                [g.length^2/3;g.length^2/3;g.radius^2/2];
            chuteForce = zeros(3,1);
            if stage == 3 && chuteFraction > 0
                attachmentVelocity = relativeBody+cross(omega,g.attachmentOffset);
                chuteForce = -.5*rho*1.5*craft.ChuteArea*chuteFraction* ...
                    norm(attachmentVelocity)*attachmentVelocity;
            end
            force = bodyForce+chuteForce;
            torque = cross(g.cpOffset,bodyForce) + ...
                cross(g.attachmentOffset,chuteForce)-damping.*omega;
            if nargout > 2
                details = struct('bodyForce',bodyForce,'chuteForce',chuteForce, ...
                    'cpOffset',g.cpOffset,'attachmentOffset',g.attachmentOffset, ...
                    'dragArea',dragArea,'damping',damping);
            end
        end

        function rate = angularRateBound(stage,craft,relativeBody,omega,rho,chuteFraction,inertia,state)
            % Conservative explicit-step bound for drag Jacobian and
            % restoring stiffness; a fast, inflated chute can otherwise be
            % stiff even when the capsule starts with zero angular speed.
            if nargin<8, state=struct('stage',stage,'fairingJettisoned',true); end
            g = msp.Aerodynamics.geometry(stage,craft,state);
            bodyArea = max(max(1,g.axialCoefficient)*g.area, ...
                .8*2*g.radius*g.length);
            chuteArea = 1.5*craft.ChuteArea*chuteFraction*(stage == 3);
            cp = norm(g.cpOffset); attachment = norm(g.attachmentOffset);
            speed = norm(relativeBody);
            bodySpeed = speed+norm(omega)*cp;
            chuteSpeed = speed+norm(omega)*attachment;
            damping = .5*rho*g.area*(speed+g.radius*norm(omega))* ...
                max(g.length^2/3,g.radius^2/2);
            derivative = rho*(bodyArea*bodySpeed*cp^2 + ...
                chuteArea*chuteSpeed*attachment^2)+damping;
            stiffness = .5*rho*(bodyArea*bodySpeed^2*cp + ...
                chuteArea*chuteSpeed^2*attachment);
            rate = max([norm(omega),derivative/min(inertia),sqrt(stiffness/min(inertia))]);
        end

        function rate = linearRateBound(stage,craft,relativeBody,omega,rho,chuteFraction,mass,state)
            if nargin<8, state=struct('stage',stage,'fairingJettisoned',true); end
            g = msp.Aerodynamics.geometry(stage,craft,state);
            bodyArea = max(max(1,g.axialCoefficient)*g.area, ...
                .8*2*g.radius*g.length);
            chuteArea = 1.5*craft.ChuteArea*chuteFraction*(stage == 3);
            speed = norm(relativeBody);
            bodySpeed = speed+norm(omega)*norm(g.cpOffset);
            chuteSpeed = speed+norm(omega)*norm(g.attachmentOffset);
            rate = rho*(bodyArea*bodySpeed+chuteArea*chuteSpeed)/mass;
        end
    end
end
