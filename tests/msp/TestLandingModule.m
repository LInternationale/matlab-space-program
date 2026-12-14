classdef TestLandingModule < matlab.unittest.TestCase
    methods (TestClassSetup)
        function projectPath(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end
    methods (Test)
        function landerCanBeTheRetainedControlStage(testCase)
            lander="巡游着陆器";
            for stack={lander,[lander,"分离环","长油箱","主发动机"]}
                craft=msp.assembleAxial(stack{1});
                sim=msp.Simulation(msp.defaultWorld(),craft);
                testCase.verifyEqual(craft.StackStages(end).Fuel,craft.Lander.FuelCapacity);
                sim.launch();
                testCase.verifyTrue(sim.State.engineIgnited(sim.State.stage));
                sim.step(12,struct('throttle',1,'sas','hold'));
                testCase.assertEqual(sim.State.phase,"flight");
                if numel(stack{1})>1
                    sim.separateStage(); sim.igniteEngine();
                end
                sim.separateStage();
                testCase.verifyEqual(sim.State.stage,2);
                seq=msp.StagingSequence.describe(sim.snapshot());
                testCase.verifyEqual(seq.NextAction,"fairing");
                sim.jettisonFairing();
                seq=msp.StagingSequence.describe(sim.snapshot());
                testCase.verifyEqual(seq.NextAction,"none");
                sim.loadScenario('return');
                saved=sim.exportState();
                restored=msp.Simulation(); restored.restore(saved);
                testCase.verifyEqual(restored.exportState(),saved);
                testCase.verifyEqual(restored.State.stage,2);
            end
            testCase.verifyError(@()msp.assembleAxial(["短油箱","主发动机"]),'msp:Stack');
        end

        function lunarStackUsesWorkshopPartsAndPreservesUpperStageFuel(testCase)
            craft=msp.blueGhostCraft();
            testCase.verifyEqual(craft,msp.assembleAxial(msp.axialParts(craft)));
            sim=msp.Simulation(msp.defaultWorld(),craft);
            stages=craft.StackStages;
            testCase.assertNumElements(stages,3);
            sim.launch(); sim.step(.5,struct('sas','hold','throttle',1));
            testCase.assertEqual(sim.State.phase,"flight");
            testCase.verifyLessThan(sim.State.fuel(1),stages(1).Fuel);
            sim.separateStage();
            testCase.verifyEqual(sim.Craft.Thrust1,stages(2).Thrust);
            testCase.verifyEqual(sim.State.fuel,[stages(2).Fuel;stages(3).Fuel]);
            sim.igniteEngine(); sim.step(.1,struct('sas','hold','throttle',1));
            testCase.verifyLessThan(sim.State.fuel(1),stages(2).Fuel);
            sim.separateStage();
            testCase.verifyEqual(sim.State.stackIndex,3);
            testCase.verifyEqual(sim.State.fuel,[0;stages(3).Fuel]);
            testCase.verifyEqual(sim.Craft.Lander.Thrust,sim.Craft.Thrust2);
            testCase.verifyGreaterThan(sim.telemetry().deltaV,7000);
            saved=sim.exportState(); restored=msp.Simulation(); restored.restore(saved);
            testCase.verifyEqual(restored.exportState(),saved);
        end

        function moduleIsIndependentOfItsLaunchVehicle(testCase)
            original=msp.Simulation(); base=original.Craft;
            craft=msp.LandingModule.install(base); module=msp.LandingModule.definition();
            testCase.verifyEqual(craft.Fuel1,base.Fuel1);
            testCase.verifyEqual(craft.Thrust1,base.Thrust1);
            testCase.verifyEqual(craft.PayloadMass,base.PayloadMass);
            testCase.verifyEqual(craft.Lander,module);
            testCase.verifyEqual([craft.Dry2 craft.Fuel2 craft.Thrust2 craft.Isp2], ...
                [module.DryMass module.FuelCapacity module.Thrust module.Isp]);
            testCase.verifyEqual(original.Craft,base);
            testCase.verifyFalse(isfield(base,'Lander'));
        end

        function installedMassInertiaAndActuatorArmArePhysical(testCase)
            craft=msp.LandingModule.install(); sim=msp.Simulation(msp.defaultWorld(),craft);
            sim.loadScenario('orbit'); snapshot=sim.snapshot();
            expected=craft.PayloadMass+craft.Dry2+sim.State.fuel(2)+sim.State.rcsFuel;
            testCase.verifyEqual(snapshot.Telemetry.mass,expected);
            shape=msp.Aerodynamics.geometry(2,craft);
            testCase.verifyEqual(shape.length,craft.Lander.Height);
            capability=msp.AttitudeActuators.limits(craft,2,craft.Thrust2,craft.RCSFuel,true);
            testCase.verifyEqual(capability.Gimbal(1), ...
                min(craft.ControlTorque,craft.Thrust2*craft.Lander.Height/2*sind(craft.GimbalAngle)), ...
                'AbsTol',1e-10);
        end

        function landerDefinitionAndSurfaceModeSurviveSaveRestore(testCase)
            sim=msp.Simulation(msp.defaultWorld(),msp.LandingModule.install()); sim.loadScenario('orbit');
            sim.step(.1,struct('sas','surface-retrograde','throttle',0));
            saved=sim.exportState(); restored=msp.Simulation(); restored.importState(saved);
            testCase.verifyEqual(restored.Craft.Lander,sim.Craft.Lander);
            testCase.verifyEqual(restored.State.sas,"surface-retrograde");
            testCase.verifyEqual(restored.exportState(),saved);
            bad=saved; bad.Craft.Lander.MaxTiltDeg=90;
            testCase.verifyError(@()restored.importState(bad),'msp:InvalidLander');
            testCase.verifyEqual(restored.exportState(),saved);
        end

        function allConfiguredBodiesAcceptSafeLanderContact(testCase)
            definition=loadTestSystem(); world=msp.WorldDefinition.flightWorld(definition);
            for body=world.System.Bodies
                sim=msp.Simulation(world,msp.LandingModule.install()); sim.loadScenario('orbit');
                flight=sim.exportState();
                reference=msp.ReferenceFrame.describe(world,0,flight.State.r,flight.State.v,body.Id);
                position=reference.Center+[body.Radius+.1;0;0];
                reference=msp.ReferenceFrame.describe(world,0,position,flight.State.v,body.Id);
                flight.State.r=position; flight.State.v=reference.AirVelocity+[-1;0;0];
                flight.State.referenceBodyId=body.Id; flight.State.q=[sqrt(.5);0;sqrt(.5);0];
                flight.State.holdQ=flight.State.q; flight.State.omega=zeros(3,1);
                sim.importState(flight); sim.step(.5,struct('sas','manual','throttle',0));
                testCase.verifyEqual(sim.State.phase,"landed",char(body.Id));
                testCase.verifyEqual(sim.State.contactBodyId,body.Id);
                guide=msp.ManeuverGuidance();
                forecast=guide.describe(sim.snapshot());
                testCase.verifyEqual(forecast.ReferenceName,string(body.Name));
                testCase.verifyLessThan(sim.State.impactSpeed,sim.Craft.Lander.MaxTouchdownSpeed);
            end
        end

        function excessHorizontalContactIsNotASuccess(testCase)
            world=msp.defaultWorld(); world.AtmosphereHeight=0; world.SeaLevelDensity=0;
            sim=msp.Simulation(world,msp.LandingModule.install()); sim.loadScenario('orbit');
            flight=sim.exportState(); flight.State.r=[world.Radius+.05;0;0];
            flight.State.v=cross(msp.WorldSurface.angularVelocity(world),flight.State.r)+[-1;4;0];
            flight.State.q=[sqrt(.5);0;sqrt(.5);0]; flight.State.holdQ=flight.State.q;
            sim.importState(flight); sim.step(.2,struct('sas','manual','throttle',0));
            testCase.verifyEqual(sim.State.phase,"crashed");
            testCase.verifyLessThan(sim.State.impactSpeed,5);
        end
    end
end
