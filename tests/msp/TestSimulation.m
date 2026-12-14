classdef TestSimulation < matlab.unittest.TestCase
    %TESTSIMULATION Physical invariants and game-state boundaries for MSP.
    % Tests run without figures, timers, or non-MATLAB toolboxes.

    methods (TestClassSetup)
        function addProjectPath(testCase)
            root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end

    methods (Test)
        function attitudeReadoutMatchesAnalyticLocalHorizon(testCase)
            sim = msp.Simulation();
            sim.loadScenario('orbit');
            state = sim.exportState();
            % At r=+X: local up=+X, east=+Y, north=+Z. Columns encode
            % level east, +90 roll east, -90 roll east, and level north.
            s = sqrt(0.5);
            quaternions = [0.5, s, 0, s; -0.5, -s, 0, 0; ...
                -0.5, 0, s, 0; -0.5, 0, s, -s];
            expected = [0 90 0; 0 90 90; 0 90 -90; 0 0 0];
            for k = 1:size(quaternions,2)
                state.State.q = quaternions(:,k);
                sim.restore(state);
                telemetry = sim.telemetry();
                testCase.verifyEqual( ...
                    [telemetry.pitchDeg telemetry.headingDeg telemetry.rollDeg], ...
                    expected(k,:), 'AbsTol', 1e-10);
            end
        end

        function circularCoastMatchesInclinedAnalyticOrbit(testCase)
            sim = TestSimulation.circularFixture();
            initial = sim.State;
            radius = norm(initial.r);
            angularRate = sqrt(sim.World.Mu / radius^3);
            duration = pi / (2 * angularRate);

            TestSimulation.advance(sim, duration, 0.05, TestSimulation.idle());
            expectedR = initial.r * cos(angularRate * duration) + ...
                initial.v / angularRate * sin(angularRate * duration);
            expectedV = -initial.r * angularRate * sin(angularRate * duration) + ...
                initial.v * cos(angularRate * duration);

            testCase.verifyLessThan(norm(sim.State.r - expectedR), 0.002);
            testCase.verifyLessThan(norm(sim.State.v - expectedV), 0.002);
            testCase.verifyGreaterThan(abs(sim.State.r(3)), 50, ...
                'The inclined test orbit must not collapse into an xy-plane orbit.');
        end

        function vacuumCoastConservesEnergyAndAngularMomentum(testCase)
            sim = TestSimulation.circularFixture();
            initial = sim.State;
            energy0 = dot(initial.v, initial.v) / 2 - ...
                sim.World.Mu / norm(initial.r);
            momentum0 = cross(initial.r, initial.v);
            period = 2 * pi * sqrt(norm(initial.r)^3 / sim.World.Mu);

            TestSimulation.advance(sim, period, 0.05, TestSimulation.idle());
            final = sim.State;
            energy = dot(final.v, final.v) / 2 - sim.World.Mu / norm(final.r);
            momentum = cross(final.r, final.v);

            testCase.verifyLessThan(abs((energy - energy0) / energy0), 1e-5);
            testCase.verifyLessThan(norm(momentum - momentum0) / norm(momentum0), 1e-5);
        end

        function smallerStepImprovesCoastSolution(testCase)
            coarse = TestSimulation.circularFixture();
            fine = TestSimulation.circularFixture();
            initial = coarse.State;
            rate = sqrt(coarse.World.Mu / norm(initial.r)^3);
            duration = 3;
            expected = initial.r * cos(rate * duration) + ...
                initial.v / rate * sin(rate * duration);

            TestSimulation.advance(coarse, duration, 0.05, TestSimulation.idle());
            TestSimulation.advance(fine, duration, 0.025, TestSimulation.idle());

            coarseError = norm(coarse.State.r - expected);
            fineError = norm(fine.State.r - expected);
            testCase.verifyLessThan(fineError, coarseError / 3, ...
                'The smaller physical step must improve this smooth reference orbit.');
        end

        function finiteBurnMatchesRocketEquation(testCase)
            sim = TestSimulation.vacuumFixture(1e-9, 100);
            snap = sim.snapshot();
            snap.State = TestSimulation.airborne(snap.State);
            snap.State.r = [0; 0; 1e6];
            snap.State.v = zeros(3, 1);
            snap.State.q = [1; 0; 0; 0];
            snap.State.stage = 1;
            sim.restore(snap);
            before = sim.telemetry();
            initialFuel = sim.State.fuel;
            g0 = 9.80665;
            massFlow = sim.Craft.Thrust1 / (sim.Craft.Isp1 * g0);
            duration = min(2, initialFuel(1) / (4 * massFlow));
            controls = TestSimulation.idle();
            controls.throttle = 1;

            TestSimulation.advance(sim, duration, 0.02, controls);
            after = sim.telemetry();
            expectedMass = before.mass - massFlow * duration;
            expectedSpeed = sim.Craft.Isp1 * g0 * log(before.mass / expectedMass);

            testCase.verifyEqual(after.mass, expectedMass, 'AbsTol', 1e-7);
            testCase.verifyEqual(sim.State.fuel(2), initialFuel(2), 'AbsTol', 1e-9);
            testCase.verifyEqual(sim.State.v(3), expectedSpeed, 'AbsTol', 2e-3);
            testCase.verifyLessThan(norm(sim.State.v(1:2)), 1e-8);
        end

        function fuelExhaustionNeverProducesNegativeFuelOrPhantomThrust(testCase)
            sim = TestSimulation.vacuumFixture(1e-9, 100);
            snap = sim.snapshot();
            snap.State = TestSimulation.airborne(snap.State);
            snap.State.r = [0; 0; 1e6];
            snap.State.v = zeros(3, 1);
            snap.State.q = [1; 0; 0; 0];
            snap.State.fuel(1) = 0.01;
            snap.State.stage = 1;
            sim.restore(snap);
            initialTelemetry = sim.telemetry();
            expectedDeltaV = sim.Craft.Isp1 * 9.80665 * ...
                log(initialTelemetry.mass / (initialTelemetry.mass - 0.01));
            controls = TestSimulation.idle();
            controls.throttle = 1;

            TestSimulation.advance(sim, 0.5, 0.05, controls);
            speedAtEmpty = sim.State.v;
            TestSimulation.advance(sim, 0.5, 0.05, controls);
            telemetry = sim.telemetry();

            testCase.verifyEqual(sim.State.fuel(1), 0, 'AbsTol', 1e-12);
            testCase.verifyGreaterThanOrEqual(sim.State.fuel, zeros(2, 1));
            testCase.verifyEqual(telemetry.thrust, 0, 'AbsTol', 1e-12);
            testCase.verifyEqual(speedAtEmpty(3), expectedDeltaV, 'AbsTol', 1e-8);
            testCase.verifyEqual(sim.State.v, speedAtEmpty, 'AbsTol', 1e-8);
        end

        function stagingRemovesOnlyDiscardedStageMass(testCase)
            sim = TestSimulation.vacuumFixture(1e-9, 100);
            snap = sim.snapshot();
            snap.State = TestSimulation.airborne(snap.State);
            snap.State.r = [0; 0; 1e6];
            snap.State.stage = 1;
            sim.restore(snap);
            before = sim.telemetry();
            fuel = sim.State.fuel;
            position = sim.State.r;

            sim.separateStage();
            afterFirst = sim.telemetry();
            testCase.verifyEqual(sim.State.stage, 2);
            testCase.verifyEqual(before.mass - afterFirst.mass, ...
                sim.Craft.Dry1 + fuel(1), 'AbsTol', 1e-8);
            testCase.verifyEqual(sim.State.fuel(2), fuel(2));
            testCase.verifyEqual(sim.State.r, position);

            sim.separateStage();
            capsule = sim.telemetry();
            testCase.verifyEqual(sim.State.stage, 3);
            testCase.verifyEqual(afterFirst.mass - capsule.mass, ...
                sim.Craft.Dry2 + fuel(2), 'AbsTol', 1e-8);
            testCase.verifyEqual(capsule.mass, sim.Craft.PayloadMass+sim.State.rcsFuel, 'AbsTol', 1e-8);
            sim.separateStage();
            testCase.verifyEqual(sim.State.stage, 3);
        end

        function insufficientThrustCannotLeaveLaunchPad(testCase)
            world = msp.defaultWorld();
            world.RotationRate = 0;
            sim = msp.Simulation(world);
            craft = sim.Craft;
            craft.PayloadMass = 100 * craft.Thrust1 / (world.Mu / world.Radius^2);
            sim.configure(craft);
            sim.launch();
            controls = TestSimulation.idle();
            controls.throttle = 1;

            TestSimulation.advance(sim, 1, 0.05, controls);
            telemetry = sim.telemetry();
            testCase.verifyLessThanOrEqual(telemetry.altitude, 1e-6);
            testCase.verifyLessThan(norm(sim.State.v), 1e-6);
            testCase.verifyNotEqual(string(sim.State.phase), "crashed");
        end

        function orbitPresetDoesNotFabricatePreviousMissionCompletion(testCase)
            sim = msp.Simulation();
            sim.loadScenario('orbit');
            testCase.verifyFalse(sim.State.orbitAchieved);
            telemetry = sim.telemetry();
            testCase.verifyGreaterThan(telemetry.periapsis, ...
                sim.World.AtmosphereHeight);

            sim.step(0.05, TestSimulation.idle());
            testCase.verifyTrue(sim.State.orbitAchieved);
            sim.reset();
            testCase.verifyFalse(sim.State.orbitAchieved);
        end

        function airDragRemovesMechanicalEnergy(testCase)
            world = msp.defaultWorld();
            world.RotationRate = 0;
            sim = msp.Simulation(world);
            snap = sim.snapshot();
            snap.State = TestSimulation.airborne(snap.State);
            snap.State.r = [world.Radius + 1000; 0; 0];
            snap.State.v = [0; 400; 100];
            snap.State.stage = 3;
            snap.State.fuel(:) = 0;
            sim.restore(snap);
            before = dot(sim.State.v, sim.State.v) / 2 - world.Mu / norm(sim.State.r);

            sim.step(0.2, TestSimulation.idle());
            after = dot(sim.State.v, sim.State.v) / 2 - world.Mu / norm(sim.State.r);
            testCase.verifyLessThan(after, before - 1);
        end

        function gentleTouchdownAndFastImpactHaveDifferentOutcomes(testCase)
            gentle = TestSimulation.groundFixture(1);
            fast = TestSimulation.groundFixture(100);

            gentle.step(0.2, TestSimulation.idle());
            fast.step(0.2, TestSimulation.idle());

            testCase.verifyEqual(string(gentle.State.phase), "landed");
            testCase.verifyEqual(string(fast.State.phase), "crashed");
            testCase.verifyGreaterThanOrEqual(norm(gentle.State.r), gentle.World.Radius - 1e-8);
            testCase.verifyGreaterThanOrEqual(norm(fast.State.r), fast.World.Radius - 1e-8);
            testCase.verifyEqual(gentle.State.v, zeros(3, 1), 'AbsTol', 1e-8);
        end

        function parachuteCannotDeployInVacuum(testCase)
            sim = msp.Simulation();
            sim.loadScenario('orbit');
            sim.separateStage();
            sim.deployChute();
            testCase.verifyFalse(sim.State.chute);
        end

        function attitudeStaysNormalizedUnderThreeAxisControl(testCase)
            sim = TestSimulation.vacuumFixture(1e-9, 100);
            snap = sim.snapshot();
            snap.State = TestSimulation.airborne(snap.State);
            snap.State.r = [1e6; 0; 0];
            sim.restore(snap);
            initialQ = sim.State.q;
            controls = TestSimulation.idle();
            controls.pitch = 0.7;
            controls.yaw = -0.4;
            controls.roll = 0.2;

            TestSimulation.advance(sim, 2, 0.02, controls);
            testCase.verifyEqual(norm(sim.State.q), 1, 'AbsTol', 1e-10);
            testCase.verifyGreaterThan(norm(sim.State.q - initialQ), 1e-4);
            testCase.verifyTrue(all(isfinite(sim.State.omega)));
        end

        function invalidSnapshotIsRejectedWithoutChangingLiveState(testCase)
            sim = msp.Simulation();
            original = sim.snapshot();
            invalid = original;
            invalid.State.fuel(1) = -1;

            testCase.verifyError(@() sim.restore(invalid), 'msp:InvalidSnapshot');
            testCase.verifyEqual(sim.State, original.State);
        end

        function throttleBeforeLaunchDoesNotConsumeFuel(testCase)
            sim = msp.Simulation();
            initialFuel = sim.State.fuel;
            initialTelemetry = sim.telemetry();
            controls = TestSimulation.idle();
            controls.throttle = 1;

            sim.step(1, controls);
            finalTelemetry = sim.telemetry();

            testCase.verifyFalse(sim.State.launched);
            testCase.verifyEqual(string(sim.State.phase), "pad");
            testCase.verifyEqual(sim.State.fuel, initialFuel);
            testCase.verifyEqual(finalTelemetry.mass, initialTelemetry.mass);
            testCase.verifyEqual(finalTelemetry.thrust, 0);
        end

        function deeperAtmosphereKeepsOrbitPracticeOutsideAtmosphere(testCase)
            world = msp.defaultWorld();
            world.AtmosphereHeight = world.TargetAltitude * 2;
            sim = msp.Simulation(world);

            testCase.verifyGreaterThan(sim.World.TargetAltitude, ...
                sim.World.AtmosphereHeight + 1000);
            sim.loadScenario('orbit');
            telemetry = sim.telemetry();
            testCase.verifyGreaterThan(telemetry.periapsis, ...
                sim.World.AtmosphereHeight + 1000);
            sim.step(0.05, TestSimulation.idle());
            testCase.verifyTrue(sim.State.orbitAchieved);
        end

        function snapshotRoundTripPreservesFutureTrajectory(testCase)
            original = TestSimulation.vacuumFixture(1e6, 100);
            snap = original.snapshot();
            snap.State = TestSimulation.airborne(snap.State);
            snap.State.r = [200; 0; 0];
            snap.State.v = [0; 65; 15];
            snap.State.stage = 2;
            snap.State.engineIgnited = [false;true];
            snap.State.fuel(1) = 0;
            original.restore(snap);
            controls = TestSimulation.idle();
            controls.throttle = 0.15;
            controls.yaw = 0.2;
            TestSimulation.advance(original, 0.4, 0.02, controls);

            saved = original.exportState();
            restored = msp.Simulation();
            restored.importState(saved);
            TestSimulation.advance(original, 0.6, 0.02, controls);
            TestSimulation.advance(restored, 0.6, 0.02, controls);

            testCase.verifyEqual(restored.World, original.World);
            testCase.verifyEqual(restored.Craft, original.Craft);
            testCase.verifyEqual(restored.State.t, original.State.t, 'AbsTol', 1e-12);
            testCase.verifyEqual(restored.State.r, original.State.r, 'AbsTol', 1e-8);
            testCase.verifyEqual(restored.State.v, original.State.v, 'AbsTol', 1e-8);
            testCase.verifyEqual(restored.State.q, original.State.q, 'AbsTol', 1e-12);
            testCase.verifyEqual(restored.State.fuel, original.State.fuel, 'AbsTol', 1e-9);
            testCase.verifyEqual(restored.State.phase, original.State.phase);
        end

        function inconsistentFlightSnapshotIsRejectedAtomically(testCase)
            sim = msp.Simulation();
            original = sim.exportState();
            invalid = original;
            invalid.State.phase = "flight";
            invalid.State.r = [sim.World.Radius + 100; 0; 0];
            invalid.State.launched = false;

            testCase.verifyError(@() sim.restore(invalid), 'msp:InvalidSnapshot');
            testCase.verifyEqual(sim.exportState(), original);

            invalid = original;
            invalid.State.chuteFraction = 1;
            invalid.State.chute = false;
            testCase.verifyError(@() sim.restore(invalid), 'msp:InvalidSnapshot');
            testCase.verifyEqual(sim.exportState(), original);
        end

        function completedFlightsDoNotAdvanceOrConsumePropellant(testCase)
            speeds = [1, 100];
            controls = TestSimulation.idle();
            controls.throttle = 1;
            controls.pitch = 1;
            for speed = speeds
                sim = TestSimulation.groundFixture(speed);
                sim.step(0.2, TestSimulation.idle());
                testCase.assertTrue(ismember(string(sim.State.phase), ["landed", "crashed"]));
                terminal = sim.exportState();

                sim.step(2, controls);

                testCase.verifyEqual(sim.exportState(), terminal);
                telemetry = sim.telemetry();
                testCase.verifyEqual(telemetry.thrust, 0);
            end
        end
    end

    methods (Static, Access = private)
        function controls = idle()
            controls = struct('throttle', 0, 'pitch', 0, 'yaw', 0, ...
                'roll', 0, 'sas', 'manual');
        end

        function sim = vacuumFixture(mu, radius)
            world = msp.defaultWorld();
            world.Radius = radius;
            world.Mu = mu;
            world.SeaLevelDensity = 0;
            world.AtmosphereHeight = 0;
            world.RotationRate = 0;
            sim = msp.Simulation(world);
        end

        function state = airborne(state)
            state.phase = 'flight';
            state.launched = true;
            state.engineIgnited = [true;false];
            state.chute = false;
            state.throttle = 0;
            state.omega = zeros(3, 1);
        end

        function sim = circularFixture()
            sim = TestSimulation.vacuumFixture(1e6, 100);
            snap = sim.snapshot();
            snap.State = TestSimulation.airborne(snap.State);
            radius = 200;
            inclination = 0.47;
            snap.State.r = [radius; 0; 0];
            snap.State.v = sqrt(sim.World.Mu / radius) * ...
                [0; cos(inclination); sin(inclination)];
            snap.State.stage = 3;
            snap.State.fuel(:) = 0;
            sim.restore(snap);
        end

        function sim = groundFixture(speed)
            sim = TestSimulation.vacuumFixture(1e-9, 100);
            snap = sim.snapshot();
            snap.State = TestSimulation.airborne(snap.State);
            snap.State.r = [100.1; 0; 0];
            snap.State.v = [-speed; 0; 0];
            snap.State.q = [0.5; 0.5; 0.5; 0.5];
            snap.State.stage = 3;
            snap.State.fuel(:) = 0;
            sim.restore(snap);
        end

        function advance(sim, duration, step, controls)
            remaining = duration;
            while remaining > 1e-12
                h = min(step, remaining);
                sim.step(h, controls);
                remaining = remaining - h;
            end
        end
    end
end
