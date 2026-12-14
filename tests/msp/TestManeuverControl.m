classdef TestManeuverControl < matlab.unittest.TestCase
    %TESTMANEUVERCONTROL Physical attitude targeting and actual burn accounting.
    methods (TestClassSetup)
        function addProjectPath(testCase)
            root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end

    methods (Test)
        function normalAndRadialModesUseFiniteTorque(testCase)
            modes = ["normal","antinormal","radial","antiradial"];
            targets = [0 0 1 -1;0 0 0 0;1 -1 0 0];
            for k = 1:numel(modes)
                sim = TestManeuverControl.fixture(3);
                initial = TestManeuverControl.nose(sim.State.q);
                sim.step(.02,struct('sas',modes(k),'throttle',0));
                immediate = TestManeuverControl.nose(sim.State.q);
                testCase.verifyLessThan(norm(immediate-initial),.01, ...
                    'Selecting SAS must not snap attitude to the target.');
                sim.step(8,struct('sas',modes(k),'throttle',0));
                testCase.verifyGreaterThan(dot(TestManeuverControl.nose(sim.State.q),targets(:,k)),.98);
                testCase.verifyEqual(norm(sim.State.q),1,'AbsTol',1e-12);
                testCase.verifyEqual(sim.State.engineDeltaV,zeros(3,1));
            end
        end

        function maneuverTargetIsInertialAndDoesNotIgniteEngine(testCase)
            sim = TestManeuverControl.fixture(2);
            target = [10;20;30];
            saved = sim.exportState();
            sim.step(20,struct('sas','maneuver','throttle',0,'targetDirection',target));
            testCase.verifyGreaterThan(dot(TestManeuverControl.nose(sim.State.q),target/norm(target)),.98);
            testCase.verifyEqual(sim.State.maneuverDirection,target);
            testCase.verifyEqual(sim.State.fuel,saved.State.fuel);
            testCase.verifyEqual(sim.State.engineDeltaV,zeros(3,1));
        end

        function absentTargetKeepsTheCurrentAttitudeWithoutFailure(testCase)
            sim = TestManeuverControl.fixture(3);
            initial = sim.State.q;
            sim.step(.2,struct('sas','maneuver','throttle',0,'targetDirection',[]));
            testCase.verifyEqual(sim.State.q,initial,'AbsTol',1e-12);
            testCase.verifyEqual(sim.State.maneuverDirection,zeros(3,1));
            testCase.verifyEqual(sim.State.omega,zeros(3,1),'AbsTol',1e-12);
        end

        function engineDeltaVMatchesVacuumVelocityIncludingGimbal(testCase)
            sim = TestManeuverControl.fixture(1);
            velocity = sim.State.v;
            sim.step(2,struct('sas','manual','throttle',.6,'pitch',.3,'yaw',-.2,'roll',.1));
            testCase.verifyGreaterThan(norm(sim.State.engineDeltaV),5);
            testCase.verifyEqual(sim.State.engineDeltaV,sim.State.v-velocity,'AbsTol',1e-9);
            before = sim.State.engineDeltaV;
            sim.step(.5,struct('sas','manual','throttle',0,'pitch',1));
            testCase.verifyEqual(sim.State.engineDeltaV,before);
        end

        function absentOrUnignitedEngineDoesNotCountRcsTorqueAsBurn(testCase)
            for stage = [1 3]
                sim = TestManeuverControl.fixture(stage);
                saved = sim.exportState(); saved.State.engineIgnited(:) = false;
                sim.restore(saved);
                sim.step(.5,struct('sas','manual','throttle',1,'pitch',1));
                testCase.verifyEqual(sim.State.engineDeltaV,zeros(3,1));
                testCase.verifyLessThan(sim.State.rcsFuel,saved.State.rcsFuel);
                testCase.verifyEqual(sim.State.fuel,saved.State.fuel);
            end
        end

        function zeroStepDoesNotChangeGuidanceFuelOrAttitude(testCase)
            sim = TestManeuverControl.fixture(2);
            saved = sim.exportState();
            sim.step(0,struct('sas','maneuver','throttle',1,'targetDirection',[4;5;6]));
            testCase.verifyEqual(sim.exportState(),saved);
        end

        function partialContactStepInterpolatesEngineContribution(testCase)
            sim = TestManeuverControl.fixture(2);
            saved = sim.exportState();
            saved.State.r = [sim.World.Radius+.01;0;0];
            saved.State.v = [-2;0;0];
            saved.State.q = [1;0;0;0]; saved.State.holdQ = saved.State.q;
            sim.restore(saved);
            before = sim.telemetry();
            sim.step(.05,struct('sas','manual','throttle',.001));
            after = sim.telemetry();
            expected = sim.Craft.Isp2*9.80665*log(before.mass/after.mass);
            testCase.verifyLessThan(sim.State.t,.05);
            testCase.verifyGreaterThan(sim.State.t,0);
            testCase.verifyEqual(sim.State.engineDeltaV,[0;0;expected],'AbsTol',1e-8);
        end

        function legacySaveDefaultsAndNewGuidanceStateRoundTrip(testCase)
            sim = TestManeuverControl.fixture(2);
            legacy = sim.exportState();
            legacy.State = rmfield(legacy.State,{'engineDeltaV','maneuverDirection'});
            sim.restore(legacy);
            testCase.verifyEqual(sim.State.engineDeltaV,zeros(3,1));
            testCase.verifyEqual(sim.State.maneuverDirection,zeros(3,1));
            sim.step(.2,struct('sas','maneuver','throttle',.2,'targetDirection',[1;2;3]));
            saved = sim.exportState();
            restored = msp.Simulation(); restored.restore(saved);
            testCase.verifyEqual(restored.exportState(),saved);
            invalid = saved; invalid.State.engineDeltaV = [0;nan;0];
            testCase.verifyError(@()restored.restore(invalid),'msp:InvalidSnapshot');
            testCase.verifyEqual(restored.exportState(),saved);
        end
    end

    methods (Static,Access=private)
        function sim = fixture(stage)
            world = msp.defaultWorld();
            world.Radius = 100; world.Mu = 1e-9;
            world.AtmosphereHeight = 0; world.SeaLevelDensity = 0; world.RotationRate = 0;
            sim = msp.Simulation(world);
            saved = sim.exportState();
            saved.State.phase = "flight"; saved.State.launched = true;
            saved.State.stage = stage;
            if stage <= 2, saved.State.engineIgnited(stage) = true; end
            saved.State.r = [10000;0;0]; saved.State.v = [0;20;0];
            saved.State.q = [cos(pi/8);ones(3,1)*sin(pi/8)/sqrt(3)];
            saved.State.holdQ = saved.State.q;
            sim.restore(saved);
        end

        function axis = nose(q)
            vector = [0;0;1];
            axis = (q(1)^2-dot(q(2:4),q(2:4)))*vector + ...
                2*q(2:4)*dot(q(2:4),vector)+2*q(1)*cross(q(2:4),vector);
        end
    end
end
