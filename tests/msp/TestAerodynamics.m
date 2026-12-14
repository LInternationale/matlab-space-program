classdef TestAerodynamics < matlab.unittest.TestCase
    %TESTAERODYNAMICS Loads, dissipation and coupled attitude regression cases.
    methods (TestClassSetup)
        function addProjectPath(testCase)
            root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end

    methods (Test)
        function vacuumHasNoAerodynamicForceOrTorque(testCase)
            sim = msp.Simulation();
            for stage = 1:3
                [force,torque] = msp.Aerodynamics.loads(stage,sim.Craft, ...
                    [100;-40;200],[.5;-.2;1],0,1);
                testCase.verifyEqual(force,zeros(3,1));
                testCase.verifyEqual(torque,zeros(3,1));
            end
        end

        function capsuleAndRocketHaveOppositeStableDirections(testCase)
            sim = msp.Simulation();
            [~,capsule] = msp.Aerodynamics.loads(3,sim.Craft,[80;0;-100],zeros(3,1),1,0);
            [~,rocket] = msp.Aerodynamics.loads(1,sim.Craft,[80;0;100],zeros(3,1),1,0);
            % Capsule CP ahead of COM turns the heat shield into the flow;
            % launch-stage CP aft of COM turns its nose into the flow.
            testCase.verifyLessThan(capsule(2),0);
            testCase.verifyGreaterThan(rocket(2),0);
            testCase.verifyEqual(capsule([1 3]),zeros(2,1),'AbsTol',1e-12);
        end

        function bodyAndChuteLoadsDissipateCombinedMechanicalPower(testCase)
            sim = msp.Simulation();
            velocities = [80 0 -15; -20 0 5; -100 0 30];
            spins = [.2 2 -1; -.4 1 .3; .7 -3 2];
            for stage = 1:3
                for k = 1:size(velocities,2)
                    v = velocities(:,k); omega = spins(:,k);
                    [force,torque] = msp.Aerodynamics.loads(stage,sim.Craft,v,omega,.8,.65);
                    power = dot(force,v)+dot(torque,omega);
                    testCase.verifyLessThan(power,0, ...
                        'Force and its CP torque must dissipate total air-relative mechanical power.');
                end
            end
        end

        function projectedShapeChangesDrag(testCase)
            sim = msp.Simulation();
            [nose,~] = msp.Aerodynamics.loads(3,sim.Craft,[0;0;100],zeros(3,1),1,0);
            [shield,~] = msp.Aerodynamics.loads(3,sim.Craft,[0;0;-100],zeros(3,1),1,0);
            [side,~] = msp.Aerodynamics.loads(3,sim.Craft,[100;0;0],zeros(3,1),1,0);
            testCase.verifyGreaterThan(norm(shield),norm(nose));
            testCase.verifyGreaterThan(norm(side),norm(shield));
        end

        function chutePullActsThroughTheNoseAttachment(testCase)
            sim = msp.Simulation();
            relative = [30;0;-40];
            [~,bare] = msp.Aerodynamics.loads(3,sim.Craft,relative,zeros(3,1),.8,0);
            [~,deployed,details] = msp.Aerodynamics.loads(3,sim.Craft,relative,zeros(3,1),.8,1);
            geometry = msp.Aerodynamics.geometry(3,sim.Craft);
            expected = cross(geometry.attachmentOffset,details.chuteForce);
            testCase.verifyEqual(deployed-bare,expected,'AbsTol',1e-8);
            testCase.verifyLessThan(deployed(2),bare(2));
        end

        function manualCapsuleActuallyRotatesInCrossFlow(testCase)
            sim = TestAerodynamics.fixture(true);
            initial = sim.State.q;
            sim.step(.2,struct('sas','manual','throttle',0));
            testCase.verifyGreaterThan(norm(sim.State.q-initial),.01);
            testCase.verifyGreaterThan(norm(sim.State.omega),.1);
            testCase.verifyEqual(norm(sim.State.q),1,'AbsTol',1e-12);
        end

        function finiteWheelCannotFreezeCapsuleAgainstStrongAirTorque(testCase)
            sim = TestAerodynamics.fixture(true,struct('WheelTorque',40));
            initial = sim.State.q;
            sim.step(.2,struct('sas','hold','throttle',0));
            testCase.verifyGreaterThan(norm(sim.State.q-initial),.01);
            testCase.verifyEqual(sim.State.holdQ,initial);
            testCase.verifyEqual(sim.State.rcsFuel,0);
        end

        function vacuumFreeBodyConservesRotationalEnergy(testCase)
            sim = TestAerodynamics.fixture(false);
            saved = sim.exportState();
            saved.State.omega = [.7;-.4;.5];
            sim.restore(saved);
            geometry = msp.Aerodynamics.geometry(3,sim.Craft);
            inertia = sim.Craft.PayloadMass*geometry.inertiaPerMass;
            energy = .5*sum(inertia.*sim.State.omega.^2);
            sim.step(5,struct('sas','manual','throttle',0));
            finalEnergy = .5*sum(inertia.*sim.State.omega.^2);
            testCase.verifyLessThan(abs(finalEnergy/energy-1),1e-5);
        end

        function lightCapsuleWithFastOpenChuteRemainsFiniteAndLosesEnergy(testCase)
            sim = TestAerodynamics.fixture(true,struct('PayloadMass',100));
            saved = sim.exportState();
            saved.State.v = [-180;0;0];
            saved.State.chute = true;
            saved.State.chuteFraction = 1;
            sim.restore(saved);
            before = .5*sim.Craft.PayloadMass*dot(sim.State.v,sim.State.v);
            sim.step(.2,struct('sas','manual','throttle',0));
            geometry = msp.Aerodynamics.geometry(3,sim.Craft);
            inertia = sim.Craft.PayloadMass*geometry.inertiaPerMass;
            after = .5*sim.Craft.PayloadMass*dot(sim.State.v,sim.State.v) + ...
                .5*sum(inertia.*sim.State.omega.^2);
            testCase.verifyTrue(all(isfinite([sim.State.r;sim.State.v;sim.State.q;sim.State.omega])));
            testCase.verifyLessThan(after,before);
            testCase.verifyEqual(norm(sim.State.q),1,'AbsTol',1e-12);
            testCase.verifyEqual(sim.State.phase,"flight");
        end

        function oldSnapshotsReceiveRCSDefaultsAndRoundTrip(testCase)
            original = msp.Simulation();
            legacy = original.exportState();
            legacy.State = rmfield(legacy.State,{'rcsEnabled','rcsFuel'});
            legacy.Craft = rmfield(legacy.Craft,{'WheelTorque','RCSTorque','GimbalAngle','RCSIsp','RCSFuel'});
            restored = msp.Simulation();
            restored.restore(legacy);
            testCase.verifyEqual(restored.State.rcsFuel,restored.Craft.RCSFuel);
            testCase.verifyTrue(restored.State.rcsEnabled);
            saved = restored.exportState();
            original.restore(saved);
            testCase.verifyEqual(original.exportState(),saved);
        end

        function RCSControlConsumesMassAndCanBeDisabled(testCase)
            sim = TestAerodynamics.fixture(false,struct('RCSTorque',640,'RCSFuel',12));
            initial = sim.telemetry();
            sim.step(.2,struct('sas','manual','pitch',1));
            fired = sim.telemetry();
            testCase.verifyLessThan(fired.rcsFuel,initial.rcsFuel);
            testCase.verifyEqual(initial.mass-fired.mass,initial.rcsFuel-fired.rcsFuel,'AbsTol',1e-10);
            sim.toggleRCS();
            sim.step(.2,struct('sas','manual','pitch',1));
            testCase.verifyEqual(sim.State.rcsFuel,fired.rcsFuel);
            testCase.verifyFalse(sim.State.rcsEnabled);
            telemetry = sim.telemetry();
            testCase.verifyEqual(telemetry.rcsTorqueLimit,zeros(3,1));
        end
    end

    methods (Static,Access = private)
        function sim = fixture(atmosphere,craft)
            if nargin < 2, craft = struct(); end
            defaults = struct('WheelTorque',0,'RCSTorque',0,'RCSFuel',0,'ControlTorque',0);
            names = fieldnames(craft);
            for k = 1:numel(names), defaults.(names{k}) = craft.(names{k}); end
            world = msp.defaultWorld();
            world.Radius = 100;
            world.Mu = 1e-9;
            world.RotationRate = 0;
            if ~atmosphere, world.SeaLevelDensity = 0; end
            sim = msp.Simulation(world,defaults);
            saved = sim.exportState();
            saved.State.phase = "flight";
            saved.State.launched = true;
            saved.State.stage = 3;
            saved.State.fuel(:) = 0;
            saved.State.r = [1100;0;0];
            saved.State.v = [-80;0;0];
            saved.State.q = [1;0;0;0];
            saved.State.holdQ = saved.State.q;
            sim.restore(saved);
        end
    end
end
