classdef TestAttitudeActuators < matlab.unittest.TestCase
    %TESTATTITUDEACTUATORS Torque, force and propellant must agree physically.
    methods (TestClassSetup)
        function addProjectPath(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end
    methods (Test)
        function engineOffLeavesOnlyWeakWheelWithoutRcs(testCase)
            c=TestAttitudeActuators.craft();
            out=msp.AttitudeActuators.allocate([1000;-1000;1000],c,1,0,12,.1,false);
            testCase.verifyEqual(out.Torque,[40;-40;40]);
            testCase.verifyEqual(out.EngineForceBody,zeros(3,1));
            testCase.verifyEqual(out.GimbalTorque,zeros(3,1));
            testCase.verifyEqual(out.RcsConsumed,0);
        end

        function gimbalTorqueEqualsEngineForceMoment(testCase)
            c=TestAttitudeActuators.craft(); thrust=110000;
            out=msp.AttitudeActuators.allocate([12000;-8000;0],c,1,thrust,12,.1,false);
            moment=cross([0;0;-6],out.EngineForceBody);
            testCase.verifyEqual(out.GimbalTorque,moment,'AbsTol',1e-10);
            testCase.verifyEqual(norm(out.EngineForceBody),thrust,'AbsTol',1e-9);
            testCase.verifyLessThan(out.EngineForceBody(3),thrust);
            testCase.verifyEqual(out.Torque,[12000;-8000;0],'AbsTol',1e-10);
        end

        function gimbalHasConeLimitAndCannotProduceRoll(testCase)
            c=TestAttitudeActuators.craft(); c.GimbalAngle=1;
            thrust=25000;
            out=msp.AttitudeActuators.allocate([1e6;1e6;1e6],c,2,thrust,12,.1,false);
            angle=atan2d(norm(out.EngineForceBody(1:2)),out.EngineForceBody(3));
            testCase.verifyEqual(angle,1,'AbsTol',1e-12);
            testCase.verifyEqual(norm(out.GimbalTorque),thrust*3*sind(1),'AbsTol',1e-9);
            testCase.verifyEqual(out.GimbalTorque(3),0);
            testCase.verifyEqual(out.Torque(3),c.WheelTorque);
        end

        function legacyTorqueCapsPoweredGimbal(testCase)
            c=TestAttitudeActuators.craft();
            out=msp.AttitudeActuators.allocate([1e6;1e6;0],c,1,110000,12,.1,false);
            testCase.verifyEqual(norm(out.GimbalTorque),c.ControlTorque,'AbsTol',1e-9);
        end

        function capsuleCannotGenerateMainEngineForce(testCase)
            c=TestAttitudeActuators.craft();
            out=msp.AttitudeActuators.allocate([1000;0;0],c,3,110000,12,.1,false);
            testCase.verifyEqual(out.EngineForceBody,zeros(3,1));
            testCase.verifyEqual(out.GimbalTorque,zeros(3,1));
            testCase.verifyEqual(out.Torque,[40;0;0]);
        end

        function rcsTorqueUsesPairPropellantAndFiniteBudget(testCase)
            c=TestAttitudeActuators.craft(); fuel=.005; h=.25;
            out=msp.AttitudeActuators.allocate([1000;-1000;1000],c,3,0,fuel,h,true);
            testCase.verifyEqual(out.RcsConsumed,fuel,'AbsTol',1e-14);
            spentImpulse=h*sum(abs(out.RcsTorque));
            testCase.verifyEqual(spentImpulse,fuel*1.5*9.80665*c.RCSIsp,'AbsTol',1e-12);
            testCase.verifyLessThan(max(abs(out.RcsTorque)),c.RCSTorque);
            testCase.verifyGreaterThan(out.RcsTorque(1),0);
            testCase.verifyLessThan(out.RcsTorque(2),0);
            testCase.verifyEqual(out.EngineForceBody,zeros(3,1));
        end

        function unavailableRcsCannotSpendOrApplyTorque(testCase)
            c=TestAttitudeActuators.craft();
            for enabled=[false true]
                out=msp.AttitudeActuators.allocate([1000;0;0],c,3,0,0,.1,enabled);
                testCase.verifyEqual(out.RcsTorque,zeros(3,1));
                testCase.verifyEqual(out.RcsConsumed,0);
            end
            out=msp.AttitudeActuators.allocate([1000;0;0],c,3,0,12,.1,false);
            testCase.verifyEqual(out.RcsTorque,zeros(3,1));
            testCase.verifyEqual(out.RcsConsumed,0);
        end

        function wheelAndGimbalMeetDemandWithoutWastingRcs(testCase)
            c=TestAttitudeActuators.craft();
            demand=[1000;500;20];
            out=msp.AttitudeActuators.allocate(demand,c,1,110000,12,.1,true);
            testCase.verifyEqual(out.Torque,demand,'AbsTol',1e-12);
            testCase.verifyEqual(out.WheelTorque,[40;40;20]);
            testCase.verifyEqual(out.RcsTorque,zeros(3,1));
            testCase.verifyEqual(out.RcsConsumed,0);
        end

        function fuelLimitedImpulseIsIndependentOfStepSubdivision(testCase)
            c=TestAttitudeActuators.craft(); fuel=.03; demand=[1000;1000;0];
            whole=msp.AttitudeActuators.allocate(demand,c,3,0,fuel,.5,true);
            first=msp.AttitudeActuators.allocate(demand,c,3,0,fuel,.25,true);
            second=msp.AttitudeActuators.allocate(demand,c,3,0, ...
                fuel-first.RcsConsumed,.25,true);
            testCase.verifyEqual(whole.RcsConsumed,first.RcsConsumed+second.RcsConsumed,'AbsTol',1e-14);
            testCase.verifyEqual(.5*whole.RcsTorque,.25*(first.RcsTorque+second.RcsTorque),'AbsTol',1e-10);
        end

        function availableAuthorityFollowsThrottleAndPropellant(testCase)
            c=TestAttitudeActuators.craft();
            powered=msp.AttitudeActuators.limits(c,1,110000,12,true);
            coast=msp.AttitudeActuators.limits(c,1,0,12,true);
            depleted=msp.AttitudeActuators.limits(c,1,0,0,true);
            testCase.verifyGreaterThan(powered.Combined(1),coast.Combined(1));
            testCase.verifyEqual(coast.Combined,[680;680;680]);
            testCase.verifyEqual(depleted.Combined,[40;40;40]);
            testCase.verifyEqual(powered.Gimbal(3),0);
        end
    end
    methods (Static,Access=private)
        function c = craft()
            c=struct('ControlTorque',16000,'WheelTorque',40, ...
                'RCSTorque',640,'GimbalAngle',3,'RCSIsp',220,'RCSFuel',12);
        end
    end
end
