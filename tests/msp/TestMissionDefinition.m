classdef TestMissionDefinition < matlab.unittest.TestCase
    methods (TestClassSetup)
        function projectPath(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end
    methods (Test)
        function defaultPackageSupportsEveryConfiguredBody(testCase)
            world=msp.WorldDefinition.flightWorld(loadTestSystem());
            pack=msp.MissionDefinition.loadStartup(world);
            testCase.verifyEqual(string({pack.Missions.Id}),["orbit-return","body-flyby","body-orbit","body-land"]);
            testCase.verifyEqual(pack.BodyIds,string({world.System.Bodies.Id}));
            testCase.verifyEqual(pack.HomeBodyId,world.BodyId);
            testCase.verifyTrue(all(string({pack.Missions(2:4).Target})=="selected"));
            testCase.verifyNotEmpty(pack.SourceFiles);
            testCase.verifyEqual(msp.MissionDefinition.validate(pack,world).Missions,pack.Missions);
            testCase.verifyEqual(arrayfun(@(mission)numel(mission.Steps),pack.Missions),[7 4 4 6]);
            for mission=pack.Missions
                testCase.verifyTrue(all(strlength(string({mission.Steps.Description}))>0));
            end
        end

        function solarSystemLoadsItsPhysicalLunarMissionBesideTheSharedPack(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            system=msp.WorldDefinition.load(fullfile(root,'worlds','solar-system','world.json'));
            world=msp.WorldDefinition.flightWorld(system);
            pack=msp.MissionDefinition.loadStartup(world);
            testCase.verifyNumElements(pack.SourceFiles,2);
            probe=pack.Missions(string({pack.Missions.Id})=="blue-ghost-1");
            testCase.assertNumElements(probe,1);
            testCase.verifyEqual(probe.Strategy,"land_body");
            testCase.verifyEqual(probe.Target,"moon");
            testCase.verifyEqual(probe.TargetPeriapsisAltitude,100000);
            sim=msp.Simulation(world); tracker=msp.MissionTracker(pack);
            tracker.select(probe.Id,"earth",sim.snapshot());
            testCase.verifyEqual(tracker.TargetId,"moon");
            testCase.verifyEqual(tracker.describe().Progress,0);
            sim.launch(); tracker.update(sim.snapshot());
            testCase.verifyEqual(tracker.describe().ActiveStep.Id,"parking");
            checkpoint=msp.FlightCheckpoint.capture(sim,msp.ManeuverQueue(),tracker);
            [~,~,restored]=msp.FlightCheckpoint.restore(checkpoint);
            testCase.verifyEqual(restored.describe().Steps,tracker.describe().Steps);
        end

        function startupPathsAreRelativeAndMultiplePacksMerge(testCase)
            folder=tempname; mkdir(folder); testCase.addTeardown(@()rmdir(folder,'s'));
            world=msp.defaultWorld(); raw=testCase.raw();
            first=raw; first.Missions=raw.Missions(1);
            second=raw; second.Missions=raw.Missions(2:4);
            testCase.write(fullfile(folder,'one.json'),first);
            testCase.write(fullfile(folder,'two.json'),second);
            config=fullfile(folder,'startup.json');
            testCase.write(config,struct('MissionFiles',{{'one.json','two.json'}}));
            pack=msp.MissionDefinition.loadStartup(world,config);
            testCase.verifyNumElements(pack.Missions,4);
            testCase.verifyNumElements(pack.SourceFiles,2);
            testCase.write(config,struct('MissionFile','two.json'));
            selected=msp.MissionDefinition.loadStartup(world,config);
            testCase.verifyNumElements(selected.Missions,3);
            testCase.write(config,struct('MissionFiles',{{'one.json','one-copy.json'}}));
            testCase.write(fullfile(folder,'one-copy.json'),first);
            testCase.verifyError(@()msp.MissionDefinition.loadStartup(world,config),'msp:InvalidMissionFile');
        end

        function dependenciesAllowBranchesAndRejectCycles(testCase)
            world=msp.defaultWorld(); raw=testCase.raw(); raw.Missions=raw.Missions(1);
            steps=raw.Missions.Steps;
            steps(1).Requires={'land'}; raw.Missions.Steps=steps;
            testCase.verifyError(@()msp.MissionDefinition.validate(raw,world),'msp:InvalidMissionDefinition');
            steps(1).Requires={}; steps(4).Requires={'launch','orbit'};
            raw.Missions.Steps=steps([4 3 2 1]);
            pack=msp.MissionDefinition.validate(raw,world);
            testCase.verifyEqual(pack.Missions.Steps(1).Requires,["launch","orbit"]);
            raw.Missions.Steps(1).Requires={'missing'};
            testCase.verifyError(@()msp.MissionDefinition.validate(raw,world),'msp:InvalidMissionDefinition');
        end

        function invalidPredicatesTargetsAndThresholdsAreRejected(testCase)
            world=msp.defaultWorld(); base=testCase.raw(); base.Missions=base.Missions(1);
            raw=base; raw.Missions.Target='unknown';
            testCase.verifyError(@()msp.MissionDefinition.validate(raw,world),'msp:InvalidMissionDefinition');
            raw=base; raw.Missions.Steps(1).Conditions=struct('Kind','eval','Value','system(''bad'')');
            testCase.verifyError(@()msp.MissionDefinition.validate(raw,world),'msp:InvalidMissionDefinition');
            raw=base; raw.Missions.Steps(1).Conditions=struct('Kind','altitude','Value',Inf);
            testCase.verifyError(@()msp.MissionDefinition.validate(raw,world),'msp:InvalidMissionDefinition');
            raw=base; raw.Missions.Steps(1).Conditions=struct('Kind','landed','HoldSeconds',-1);
            testCase.verifyError(@()msp.MissionDefinition.validate(raw,world),'msp:InvalidMissionDefinition');
            raw=base; raw.Missions.Strategy='execute_code';
            testCase.verifyError(@()msp.MissionDefinition.validate(raw,world),'msp:InvalidMissionDefinition');
        end

        function duplicateIdsAndEmptyPackagesAreRejected(testCase)
            world=msp.defaultWorld(); raw=testCase.raw(); raw.Missions(2).Id=raw.Missions(1).Id;
            testCase.verifyError(@()msp.MissionDefinition.validate(raw,world),'msp:InvalidMissionDefinition');
            raw=testCase.raw(); raw.Missions=raw.Missions(1);
            raw.Missions.Steps(2).Id=raw.Missions.Steps(1).Id;
            testCase.verifyError(@()msp.MissionDefinition.validate(raw,world),'msp:InvalidMissionDefinition');
            raw.Missions=struct([]);
            testCase.verifyError(@()msp.MissionDefinition.validate(raw,world),'msp:InvalidMissionDefinition');
        end

        function descriptionsAndAlternativesRemainOptionalForOldFiles(testCase)
            raw=testCase.raw(); raw.Missions=raw.Missions(3);
            raw.Missions.Steps=rmfield(raw.Missions.Steps,{'Description','AnyConditions'});
            pack=msp.MissionDefinition.validate(raw,msp.defaultWorld());
            testCase.verifyTrue(all(string({pack.Missions.Steps.Description})==""));
            testCase.verifyTrue(all(arrayfun(@(step)isempty(step.AnyConditions),pack.Missions.Steps)));
            raw.Missions.Steps(1).Description=42;
            testCase.verifyError(@()msp.MissionDefinition.validate(raw,msp.defaultWorld()),'msp:InvalidMissionDefinition');
        end

        function alternativesUseTheSameConditionValidationAndCombinedLimit(testCase)
            raw=testCase.raw(); raw.Missions=raw.Missions(1); raw.Missions.Steps=raw.Missions.Steps(1);
            raw.Missions.Steps.Conditions=[];
            raw.Missions.Steps.AnyConditions=struct('Kind','landed');
            pack=msp.MissionDefinition.validate(raw,msp.defaultWorld());
            testCase.verifyEmpty(pack.Missions.Steps.Conditions);
            testCase.verifyEqual(pack.Missions.Steps.AnyConditions.Kind,"landed");
            raw.Missions.Steps.AnyConditions=[];
            testCase.verifyError(@()msp.MissionDefinition.validate(raw,msp.defaultWorld()),'msp:InvalidMissionDefinition');
            raw.Missions.Steps.AnyConditions=struct('Kind','evaluate_code');
            testCase.verifyError(@()msp.MissionDefinition.validate(raw,msp.defaultWorld()),'msp:InvalidMissionDefinition');
            raw.Missions.Steps.Conditions=repmat(struct('Kind','landed'),1,16);
            raw.Missions.Steps.AnyConditions=struct('Kind','landed');
            testCase.verifyError(@()msp.MissionDefinition.validate(raw,msp.defaultWorld()),'msp:InvalidMissionDefinition');
        end
    end
    methods (Static,Access=private)
        function value=raw()
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            value=jsondecode(fileread(fullfile(root,'missions','default.json')));
        end
        function write(path,value)
            file=fopen(path,'w'); cleanup=onCleanup(@()fclose(file));
            fwrite(file,jsonencode(value),'char'); clear cleanup;
        end
    end
end
