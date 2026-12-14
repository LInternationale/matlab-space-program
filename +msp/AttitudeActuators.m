classdef AttitudeActuators
    %ATTITUDEACTUATORS Allocate body torque to finite physical actuators.
    % Body +Z is the nose. Engines are behind the centre of mass, at -Z.
    % Wheel torque is limited; wheel momentum storage is not modelled yet.
    % RCS consists of opposing jet pairs: each jet's effective moment arm is
    % 1.5 m, so mdot=sum(abs(torque))/(arm*g0*Isp). The pairs have zero net
    % translational force. The allocator never changes attitude directly.
    methods (Static)
        function out = allocate(demand,cfg,stage,thrust,rcsFuel,h,rcsEnabled)
            demand = demand(:);
            capability = msp.AttitudeActuators.limits( ...
                cfg,stage,thrust,rcsFuel,rcsEnabled);
            wheel = max(-capability.Wheel,min(capability.Wheel,demand));
            remaining = demand-wheel;

            % Two engine-gimbal axes share one angular cone, not a square.
            % r_engine x F = [arm*Fy; -arm*Fx; 0]. Axial force is reduced
            % by deflection, preserving the commanded engine force norm.
            gimbal = [remaining(1:2);0];
            transverse = norm(gimbal);
            if transverse > capability.Gimbal(1)
                gimbal = gimbal*(capability.Gimbal(1)/transverse);
            end
            engine = zeros(3,1);
            if stage < 3 && thrust > 0
                arm = msp.AttitudeActuators.engineArm(stage,cfg);
                engine(1:2) = [-gimbal(2);gimbal(1)]/arm;
                engine(3) = sqrt(max(0,thrust^2-dot(engine(1:2),engine(1:2))));
            end

            remaining = remaining-gimbal;
            rcs = max(-capability.Rcs,min(capability.Rcs,remaining));
            fuel = 0;
            if h > 0
                required = h*sum(abs(rcs))/(1.5*9.80665*cfg.RCSIsp);
                if required > rcsFuel
                    rcs = rcs*(max(0,rcsFuel)/required);
                    required = max(0,rcsFuel);
                end
                fuel = required;
            end
            out = struct('Torque',wheel+gimbal+rcs, ...
                'EngineForceBody',engine,'RcsConsumed',fuel, ...
                'WheelTorque',wheel,'GimbalTorque',gimbal,'RcsTorque',rcs);
        end

        function out = limits(cfg,stage,thrust,rcsFuel,rcsEnabled)
            % Per-axis envelopes. Gimbal X/Y share the stated disk radius.
            wheel = repmat(cfg.WheelTorque,3,1);
            gimbal = zeros(3,1);
            if stage < 3 && thrust > 0
                arm = msp.AttitudeActuators.engineArm(stage,cfg);
                available = min(cfg.ControlTorque,thrust*arm*sind(cfg.GimbalAngle));
                gimbal(1:2) = available;
            end
            rcs = zeros(3,1);
            if rcsEnabled && rcsFuel > 0
                rcs(:) = cfg.RCSTorque;
            end
            out = struct('Combined',wheel+gimbal+rcs, ...
                'Wheel',wheel,'Gimbal',gimbal,'Rcs',rcs);
        end
    end

    methods (Static,Access=private)
        function arm = engineArm(stage,cfg)
            arms = [6 3 0]; % Effective engine-to-COM lever, metres.
            arm = arms(stage);
            if stage==2 && isfield(cfg,'Lander'), arm=cfg.Lander.Height/2; end
        end
    end
end
