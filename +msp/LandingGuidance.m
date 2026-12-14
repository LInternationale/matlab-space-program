classdef LandingGuidance
    %LANDINGGUIDANCE Surface-relative telemetry and finite-thrust descent.
    % This controller returns commands; it never changes a physical state.
    methods (Static)
        function out=describe(snapshot,targetId)
            s=snapshot.State; world=snapshot.World;
            if nargin<2 || strlength(string(targetId))==0
                targetId=s.referenceBodyId;
            end
            reference=msp.ReferenceFrame.describe(world,s.t,s.r,s.v,targetId);
            radius=norm(reference.Position); up=reference.Position/max(radius,eps);
            velocity=s.v(:)-reference.AirVelocity;
            vertical=dot(velocity,up); horizontal=velocity-vertical*up;
            mass=snapshot.Craft.PayloadMass+s.rcsFuel+msp.PayloadFairing.mass(snapshot.Craft,s);
            if s.stage<=2, mass=mass+snapshot.Craft.Dry2+s.fuel(2); end
            if s.stage==1, mass=mass+snapshot.Craft.Dry1+s.fuel(1); end
            thrust=0; engine=false;
            if s.stage<=2 && s.fuel(s.stage)>1e-9
                thrusts=[snapshot.Craft.Thrust1 snapshot.Craft.Thrust2];
                thrust=thrusts(s.stage); engine=s.engineIgnited(s.stage);
            end
            gravity=reference.World.Mu/max(radius,1)^2;
            acceleration=thrust/mass; net=acceleration-gravity;
            altitude=max(0,radius-reference.World.Radius);
            brake=Inf;
            if net>0, brake=max(0,-vertical)^2/(2*net); end
            direction=zeros(3,1);
            if norm(velocity)>.2, direction=-velocity/norm(velocity); end
            q=s.q(:)/norm(s.q); nose=[2*(q(2)*q(4)+q(1)*q(3)); ...
                2*(q(3)*q(4)-q(1)*q(2));1-2*(q(2)^2+q(3)^2)];
            tilt=acosd(max(-1,min(1,dot(nose,up))));
            out=struct('BodyId',reference.Id,'BodyName',reference.Name, ...
                'Altitude',altitude,'SurfaceVelocity',velocity,'SurfaceSpeed',norm(velocity), ...
                'VerticalSpeed',vertical,'HorizontalSpeed',norm(horizontal),'HorizontalVelocity',horizontal, ...
                'Up',up,'Gravity',gravity,'MaxThrust',thrust,'Mass',mass, ...
                'MaxTWR',acceleration/max(gravity,eps),'MaxAcceleration',acceleration, ...
                'BrakeDistance',brake,'BrakeMargin',altitude-brake, ...
                'RetrogradeDirection',direction,'UprightDirection',up,'NoseDirection',nose, ...
                'TiltDeg',tilt,'EngineIgnited',engine,'AtmosphereHeight',reference.World.AtmosphereHeight, ...
                'HasLander',isfield(snapshot.Craft,'Lander') && s.stage==2, ...
                'CanLand',s.phase=="flight" && thrust>0 && net>0);
        end

        function [controls,details]=controls(snapshot,targetId)
            if nargin<2, targetId=""; end
            details=msp.LandingGuidance.describe(snapshot,targetId);
            g=details; direction=g.Up;
            controls=struct('sas',"maneuver",'targetDirection',direction,'throttle',0, ...
                'pitch',0,'yaw',0,'roll',0);
            details.DesiredVerticalSpeed=0; details.CommandAcceleration=zeros(3,1);
            if ~g.CanLand, return; end
            % Spend horizontal orbital speed first while gravity lowers the
            % orbit. The vertical target tightens with the available braking
            % acceleration, so this also works from an already falling state.
            net=max(.05,.75*g.MaxAcceleration-g.Gravity);
            scale=.55; clearance=max(0,g.Altitude-2);
            brakingSpeed=scale*sqrt(2*net*clearance);
            speedLimit=60;
            if g.AtmosphereHeight==0
                % At orbital altitudes an airless body permits a ballistic
                % fall before terminal braking. Below 10 km, retain the
                % descent envelope used for close approaches.
                speedLimit=max(speedLimit,.6*sqrt(2*g.Gravity*max(0,g.Altitude-10000)));
            end
            descent=max(.8,min(speedLimit,brakingSpeed));
            desiredVertical=-descent;
            % Follow dv_command/dh * dh/dt. A stationary lander requires
            % zero feedforward, even inside the curved stopping envelope.
            feedForward=0;
            falling=max(0,-g.VerticalSpeed);
            if descent>.8 && brakingSpeed<speedLimit
                feedForward=scale^2*net*falling/descent;
            elseif speedLimit>60 && speedLimit<=brakingSpeed
                feedForward=.6^2*g.Gravity*falling/descent;
            end
            verticalTime=max(.5,min(3,.15*max(g.Altitude,1)/max(descent,1)));
            verticalAccel=max(0,g.Gravity+feedForward+ ...
                (desiredVertical-g.VerticalSpeed)/verticalTime);
            horizontalTime=max(.5,min(12,.3*max(g.Altitude,1)/max(g.HorizontalSpeed,1)));
            horizontalAccel=-g.HorizontalVelocity/horizontalTime;
            lateralLimit=.65*g.MaxAcceleration;
            if g.Altitude<1000
                angle=12+48*max(0,min(1,(g.Altitude-50)/950));
                lateralLimit=min(lateralLimit,max(g.Gravity,verticalAccel)*tand(angle));
            end
            if norm(horizontalAccel)>lateralLimit
                horizontalAccel=horizontalAccel*lateralLimit/norm(horizontalAccel);
            end
            command=verticalAccel*g.Up+horizontalAccel;
            if verticalAccel<.05 && norm(horizontalAccel)<.05
                % Coast upright once lateral drift is small; do not spend
                % RCS tracking a nearly zero horizontal direction vector.
                command=zeros(3,1);
            end
            if norm(command)>1e-9, direction=command/norm(command); end
            alignment=max(0,dot(g.NoseDirection,direction));
            % Finite actuators must rotate before substantial thrust is safe.
            % Below the stopping envelope, remaining aligned thrust is used.
            gate=alignment^4;
            if g.BrakeMargin<max(10,.25*g.Altitude), gate=alignment^2; end
            throttle=min(1,norm(command)/max(g.MaxAcceleration,eps))*gate;
            controls.targetDirection=direction; controls.throttle=throttle;
            details.DesiredVerticalSpeed=desiredVertical;
            details.CommandAcceleration=command;
        end
    end
end
