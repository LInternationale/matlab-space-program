classdef TestWorldDefinition < matlab.unittest.TestCase
    %TESTWORLDDEFINITION Data-only loading, full state and snapshot validation.
    properties
        Folder
        Raw
    end
    methods (TestMethodSetup)
        function prepare(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            fixture=testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture());
            testCase.Folder=fixture.Folder;
            testCase.Raw=jsondecode(fileread(fullfile(root,'worlds','test-system','world.json')));
            testCase.Raw.Dynamics=struct('Ephemeris','kepler','SpacecraftGravity','home-central');
            for k=1:numel(testCase.Raw.Bodies)
                testCase.Raw.Bodies(k).Surface.AlbedoTexture='';
                testCase.Raw.Bodies(k).Surface.SurfaceMask='';
            end
        end
    end
    methods (Test)
        function defaultWorldLoadsEarthAndItsMission(testCase)
            system=msp.WorldDefinition.loadStartup();
            testCase.verifyEqual(system.Id,"solar-system");
            testCase.verifyEqual(system.HomeBodyId,"earth");
            testCase.verifyNumElements(system.Bodies,10);
            pack=msp.MissionDefinition.loadStartup(msp.WorldDefinition.flightWorld(system));
            testCase.verifyTrue(any(string({pack.Missions.Id})=="blue-ghost-1"));
        end

        function testWorldResolvesItsAssets(testCase)
            system=loadTestSystem();
            testCase.verifyEqual(system.Id,"msp-test-system");
            testCase.verifyNumElements(system.Bodies,3);
            testCase.verifyEqual(string({system.Bodies.Id}),["home","lith","vela"]);
            for body=system.Bodies
                testCase.verifySize(body.InitialPosition,[3 1]);
                testCase.verifySize(body.InitialVelocity,[3 1]);
                testCase.verifyTrue(isfile(body.Surface.AlbedoTexture));
                testCase.verifyTrue(isfile(body.Surface.SurfaceMask));
            end
            baseline=msp.defaultWorld(); world=msp.WorldDefinition.flightWorld(system);
            for field=["Radius","Mu","AtmosphereHeight","SeaLevelDensity","ScaleHeight","RotationRate","TargetAltitude"]
                testCase.verifyEqual(world.(field),baseline.(field),'AbsTol',1e-12);
            end
            testCase.verifyEqual(world.Surface,system.Bodies(1).Surface);
            testCase.verifyGreaterThan(norm(system.Bodies(3).InitialPosition)/world.Radius,12);
            testCase.verifyLessThan(system.Bodies(3).Rotation.AngularVelocity(3),0);
        end

        function cartesianParentFrameKeepsArbitraryOriginAndBoost(testCase)
            raw=testCase.Raw; raw.Bodies=raw.Bodies(1:2);
            origin=[1e7;-2e7;3e7]; boost=[120;-340;50];
            raw.Bodies(1).Orbit.Position=origin; raw.Bodies(1).Orbit.Velocity=boost;
            r=[1.4e6;0;0]; v=[0;500;400];
            raw.Bodies(2).Orbit=struct('Type','cartesian','Frame','parent','Position',r,'Velocity',v);
            system=testCase.loadRaw(raw);
            testCase.verifyEqual(system.Bodies(1).InitialPosition,origin);
            testCase.verifyEqual(system.Bodies(1).InitialVelocity,boost);
            testCase.verifyEqual(system.Bodies(2).InitialPosition,origin+r);
            testCase.verifyEqual(system.Bodies(2).InitialVelocity,boost+v);
        end

        function fullKeplerAnglesProducePolarEccentricState(testCase)
            raw=testCase.Raw; raw.Bodies=raw.Bodies(1:2);
            a=1.8e6; e=.2;
            raw.Bodies(2).Orbit=struct('Type','keplerian','SemiMajorAxis',a,'Eccentricity',e, ...
                'InclinationDeg',90,'LongitudeAscendingNodeDeg',90, ...
                'ArgumentPeriapsisDeg',0,'TrueAnomalyDeg',0);
            system=testCase.loadRaw(raw);
            mu=system.Bodies(1).Mu+system.Bodies(2).Mu;
            testCase.verifyEqual(system.Bodies(2).InitialPosition,[0;a*(1-e);0],'AbsTol',1e-8);
            testCase.verifyEqual(system.Bodies(2).InitialVelocity, ...
                [0;0;sqrt(mu*(1+e)/(a*(1-e)))],'AbsTol',1e-10);
        end

        function rejectsDuplicateCyclesUnknownParentsAndUnits(testCase)
            raw=testCase.Raw; raw.Bodies(3).Id=raw.Bodies(2).Id;
            testCase.verifyError(@()testCase.loadRaw(raw),'msp:InvalidWorldFile');
            raw=testCase.Raw; raw.Bodies(2).ParentId='vela'; raw.Bodies(3).ParentId='lith';
            testCase.verifyError(@()testCase.loadRaw(raw),'msp:InvalidWorldFile');
            raw=testCase.Raw; raw.Bodies(2).ParentId='missing';
            testCase.verifyError(@()testCase.loadRaw(raw),'msp:InvalidWorldFile');
            raw=testCase.Raw; raw.Units='km';
            testCase.verifyError(@()testCase.loadRaw(raw),'msp:InvalidWorldFile');
        end

        function rejectsMalformedPhysicsAndNamesItsField(testCase)
            raw=testCase.Raw; raw.Bodies(2).Rotation.Quaternion=[0;0;0;0];
            testCase.verifyError(@()testCase.loadRaw(raw),'msp:InvalidWorldFile');
            raw=testCase.Raw; raw.Bodies(2).Mu=-1;
            try
                testCase.loadRaw(raw); testCase.assertFail('Negative mu was accepted.');
            catch ex
                testCase.verifyEqual(ex.identifier,'msp:InvalidWorldFile');
                testCase.verifyTrue(contains(ex.message,'Bodies(2).Mu'));
            end
            raw=testCase.Raw; raw.Bodies(2).Orbit=struct('Type','cartesian','Frame','parent', ...
                'Position',[100;0;0],'Velocity',[0;1000;0]);
            testCase.verifyError(@()testCase.loadRaw(raw),'msp:InvalidWorldFile');
            raw=testCase.Raw; raw.Dynamics.Ephemeris='nbody';
            testCase.verifyError(@()testCase.loadRaw(raw),'msp:InvalidWorldFile');
        end

        function relativeResourceFilesAreResolvedAndMasksAreValidated(testCase)
            raw=testCase.Raw;
            imageFile=fullfile(testCase.Folder,'albedo.png'); maskFile=fullfile(testCase.Folder,'mask.png');
            imwrite(uint8(ones(3,5,3)*120),imageFile); imwrite(uint8(ones(3,5)),maskFile);
            raw.Bodies(1).Surface.AlbedoTexture='albedo.png';
            raw.Bodies(1).Surface.SurfaceMask='mask.png';
            system=testCase.loadRaw(raw);
            testCase.verifyEqual(system.Bodies(1).Surface.AlbedoTexture,string(imageFile));
            testCase.verifyEqual(system.Bodies(1).Surface.SurfaceMask,string(maskFile));
            imwrite(uint8(ones(3,5)*9),maskFile);
            testCase.verifyError(@()testCase.loadRaw(raw),'msp:InvalidWorldFile');
            raw.Bodies(1).Surface.AlbedoTexture='missing.png';
            testCase.verifyError(@()testCase.loadRaw(raw),'msp:InvalidWorldFile');
        end

        function embeddedDefinitionIsValidatedWithoutReopeningFiles(testCase)
            system=testCase.loadRaw(testCase.Raw);
            delete(system.SourceFile);
            system.Bodies(1).Surface.AlbedoTexture=string(fullfile(testCase.Folder,'absent.png'));
            restored=msp.WorldDefinition.validate(system);
            testCase.verifyEqual(restored,system);
            restored.Bodies(2).Mu=-1;
            testCase.verifyError(@()msp.WorldDefinition.validate(restored),'msp:InvalidWorldDefinition');
            restored=system; restored.Dynamics.SpacecraftGravity='nbody';
            testCase.verifyError(@()msp.WorldDefinition.validate(restored),'msp:UnsupportedWorldDynamics');
        end

        function metadataAndHarmonicsRemainAvailableWithoutActivation(testCase)
            raw=testCase.Raw; raw.Metadata.ResearchTag='principia-extension';
            raw.Bodies(1).Gravity.C=[1 0 0;0 0 0;-.001 0 0];
            raw.Bodies(1).Gravity.S=zeros(3); raw.Bodies(1).Gravity.J2=.001;
            raw.Bodies(1).Gravity.Normalization='unnormalized';
            raw.Bodies(1).FutureMaterial=struct('Albedo',.4);
            system=testCase.loadRaw(raw);
            testCase.verifyEqual(system.Metadata.ResearchTag,'principia-extension');
            testCase.verifyEqual(system.Bodies(1).Gravity.C,raw.Bodies(1).Gravity.C);
            testCase.verifyEqual(system.Bodies(1).Metadata.FutureMaterial,raw.Bodies(1).FutureMaterial);
            testCase.verifyEqual(system.Dynamics.SpacecraftGravity,"home-central");
            testCase.verifyEqual(msp.WorldDefinition.validate(system),system);
            raw.Bodies(1).Gravity.C(1,3)=1;
            testCase.verifyError(@()testCase.loadRaw(raw),'msp:InvalidWorldFile');
        end
    end
    methods (Access=private)
        function system=loadRaw(testCase,raw)
            file=fullfile(testCase.Folder,'world.json');
            writelines(jsonencode(raw),file);
            system=msp.WorldDefinition.load(file);
        end
    end
end
