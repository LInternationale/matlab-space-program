classdef TestCelestialEphemeris < matlab.unittest.TestCase
    %TESTCELESTIALEPHEMERIS Reference-frame invariance and explicit Kepler scope.
    properties
        System
    end
    methods (TestMethodSetup)
        function prepare(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            testCase.System=msp.WorldDefinition.load(fullfile(root,'worlds','test-system','world.json'));
            testCase.System.Dynamics=struct('Ephemeris',"kepler",'SpacecraftGravity',"home-central");
        end
    end
    methods (Test)
        function epochReturnsEveryCanonicalInitialStateWithoutMutation(testCase)
            system=testCase.System; before=system;
            states=msp.CelestialEphemeris.stateAt(system,0);
            testCase.verifyEqual(string({states.Id}),string({system.Bodies.Id}));
            for k=1:numel(states)
                testCase.verifyEqual(states(k).Position,system.Bodies(k).InitialPosition,'AbsTol',1e-8);
                testCase.verifyEqual(states(k).Velocity,system.Bodies(k).InitialVelocity,'AbsTol',1e-10);
                testCase.verifyEqual(states(k).BodyToInertial'*states(k).BodyToInertial,eye(3),'AbsTol',1e-12);
            end
            first=msp.CelestialEphemeris.stateAt(system,137);
            testCase.verifyEqual(msp.CelestialEphemeris.stateAt(system,137),first);
            testCase.verifyEqual(system,before);
        end

        function translatingAndBoostingWholeSystemPreservesRelativeDynamics(testCase)
            system=testCase.System; shifted=system; translation=[1e9;-4e8;6e8]; boost=[1500;-800;300];
            for k=1:numel(system.Bodies)
                shifted.Bodies(k).InitialPosition=shifted.Bodies(k).InitialPosition+translation;
                shifted.Bodies(k).InitialVelocity=shifted.Bodies(k).InitialVelocity+boost;
            end
            shifted=msp.WorldDefinition.validate(shifted); time=321;
            original=msp.CelestialEphemeris.stateAt(system,time);
            transformed=msp.CelestialEphemeris.stateAt(shifted,time);
            for k=1:numel(original)
                testCase.verifyEqual(transformed(k).Position,original(k).Position+translation+time*boost,'AbsTol',2e-6);
                testCase.verifyEqual(transformed(k).Velocity,original(k).Velocity+boost,'AbsTol',1e-9);
                testCase.verifyEqual(transformed(k).BodyToInertial,original(k).BodyToInertial);
            end
        end

        function inclinedCircularOrbitMatchesQuarterPeriodAnalytically(testCase)
            system=testCase.System; system.Bodies=system.Bodies(1:2);
            radius=1.6e6; mu=system.Bodies(1).Mu+system.Bodies(2).Mu; speed=sqrt(mu/radius);
            system.Bodies(2).InitialPosition=[0;0;radius];
            system.Bodies(2).InitialVelocity=[speed;0;0];
            system=msp.WorldDefinition.validate(system);
            quarter=pi/2*sqrt(radius^3/mu);
            states=msp.CelestialEphemeris.stateAt(system,quarter);
            testCase.verifyEqual(states(2).Position,[radius;0;0],'AbsTol',1e-5);
            testCase.verifyEqual(states(2).Velocity,[0;0;-speed],'AbsTol',1e-8);
        end

        function tiltedRetrogradeSpinUsesBodyAxesAndArbitraryInitialOrientation(testCase)
            system=testCase.System; rate=.03;
            system.Bodies(1).Rotation.Quaternion=[cos(pi/4);0;sin(pi/4);0];
            system.Bodies(1).Rotation.AngularVelocity=[0;0;-rate];
            system=msp.WorldDefinition.validate(system);
            states=msp.CelestialEphemeris.stateAt(system,pi/(2*rate));
            frame=states(1).BodyToInertial;
            testCase.verifyEqual(frame*[1;0;0],[0;-1;0],'AbsTol',1e-12);
            testCase.verifyEqual(states(1).AngularVelocityInertial,[-rate;0;0],'AbsTol',1e-12);
            testCase.verifyEqual(det(frame),1,'AbsTol',1e-12);
            world=msp.WorldDefinition.flightWorld(system);
            testCase.verifyEqual(frame,msp.WorldSurface.rotation(world,pi/(2*rate)),'AbsTol',1e-12);
        end

        function nestedChildUsesMovingParentStateRatherThanGlobalOrigin(testCase)
            system=testCase.System; child=system.Bodies(2);
            child.Id="submoon"; child.ParentId="lith"; child.Mu=1e5; child.Radius=1000;
            radius=2e5; mu=system.Bodies(2).Mu+child.Mu;
            child.InitialPosition=system.Bodies(2).InitialPosition+[0;radius;0];
            child.InitialVelocity=system.Bodies(2).InitialVelocity+[-sqrt(mu/radius);0;0];
            system.Bodies(end+1)=child; system=msp.WorldDefinition.validate(system);
            time=pi*sqrt(radius^3/mu);
            states=msp.CelestialEphemeris.stateAt(system,time);
            testCase.verifyEqual(states(4).Position-states(2).Position,[0;-radius;0],'AbsTol',1e-5);
            testCase.verifyEqual(states(4).Velocity-states(2).Velocity,[sqrt(mu/radius);0;0],'AbsTol',1e-8);
        end

        function cachedConicPathsCloseAndRootHasNoInventedOrbit(testCase)
            system=testCase.System; time=173;
            [rootPath,rootPeriod]=msp.CelestialEphemeris.orbitPath(system,'home',time);
            testCase.verifyEmpty(rootPath); testCase.verifyEqual(rootPeriod,Inf);
            [path,period]=msp.CelestialEphemeris.orbitPath(system,'lith',time,121);
            states=msp.CelestialEphemeris.stateAt(system,time);
            testCase.verifySize(path,[3 121]); testCase.verifyGreaterThan(period,0);
            testCase.verifyEqual(path(:,1),states(2).Position,'AbsTol',1e-5);
            testCase.verifyEqual(path(:,end),path(:,1),'AbsTol',1e-5);
            testCase.verifyGreaterThan(max(path(3,:))-min(path(3,:)),1e5);
        end

        function invalidTimeAndUnimplementedProviderAreRejected(testCase)
            testCase.verifyError(@()msp.CelestialEphemeris.stateAt(testCase.System,NaN),'msp:InvalidEphemerisInput');
            system=testCase.System; system.Dynamics.Ephemeris="unsupported";
            testCase.verifyError(@()msp.CelestialEphemeris.stateAt(system,0),'msp:UnsupportedWorldDynamics');
            testCase.verifyError(@()msp.CelestialEphemeris.orbitPath(testCase.System,'missing',0),'msp:InvalidEphemerisInput');
        end
    end
end
