classdef TestWorldSurfaceData < matlab.unittest.TestCase
    %TESTWORLDSURFACEDATA Body orientation, geographic frames and map assets.
    methods (TestClassSetup)
        function projectPath(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end

    methods (Test)
        function arbitraryTiltAndRetrogradeSpinShareOneFrame(testCase)
            world=msp.defaultWorld();
            world.Rotation=struct('Quaternion',[cos(pi/4);sin(pi/4);0;0], ...
                'AngularVelocity',[0;0;-.2],'Model','uniform');
            initial=[1 0 0;0 0 -1;0 1 0];
            time=7;
            turn=[cos(-.2*time) -sin(-.2*time) 0;sin(-.2*time) cos(-.2*time) 0;0 0 1];
            frame=msp.WorldSurface.rotation(world,time);
            testCase.verifyEqual(frame,initial*turn,'AbsTol',1e-12);
            testCase.verifyEqual(frame'*frame,eye(3),'AbsTol',1e-12);
            testCase.verifyEqual(det(frame),1,'AbsTol',1e-12);
            testCase.verifyEqual(msp.WorldSurface.angularVelocity(world),[0;.2;0],'AbsTol',1e-12);
            fixed=world.Radius*[1 0 0;0 1 0;0 0 1];
            [kind,color]=msp.WorldSurface.sample(frame*fixed,world,time);
            [expectedKind,expectedColor]=msp.WorldSurface.sampleFixed(fixed);
            testCase.verifyEqual(kind,expectedKind);
            testCase.verifyEqual(color,expectedColor,'AbsTol',1e-12);
        end

        function bodyAngularVelocityCanPointAwayFromGeographicPole(testCase)
            world=msp.defaultWorld();
            world.Rotation=struct('Quaternion',[1;0;0;0], ...
                'AngularVelocity',[.3;0;0],'Model','uniform');
            r=world.Radius*[.2;.5;.8];
            time=4; h=1e-5;
            numerical=(msp.WorldSurface.rotation(world,time+h)*r- ...
                msp.WorldSurface.rotation(world,time-h)*r)/(2*h);
            expected=cross(msp.WorldSurface.angularVelocity(world), ...
                msp.WorldSurface.rotation(world,time)*r);
            testCase.verifyEqual(numerical,expected,'AbsTol',5e-6);
        end

        function launchLocationAndLocalHorizonFollowBodyCoordinates(testCase)
            world=msp.defaultWorld();
            world.Rotation=struct('Quaternion',[cos(.3);0;sin(.3);0], ...
                'AngularVelocity',[0;0;-.001],'Model','uniform');
            world.Launch=struct('LatitudeDeg',35,'LongitudeDeg',70,'Altitude',123);
            time=821;
            frame=msp.WorldSurface.rotation(world,time);
            expectedFixed=(world.Radius+123)*[cosd(35)*cosd(70);cosd(35)*sind(70);sind(35)];
            position=msp.WorldSurface.launchPosition(world,time);
            testCase.verifyEqual(frame'*position,expectedFixed,'AbsTol',1e-9);
            basis=msp.WorldSurface.localBasis(position,world,time);
            eastFixed=[-sind(70);cosd(70);0];
            northFixed=[-sind(35)*cosd(70);-sind(35)*sind(70);cosd(35)];
            testCase.verifyEqual(basis(:,1),frame*eastFixed,'AbsTol',1e-12);
            testCase.verifyEqual(basis(:,2),frame*northFixed,'AbsTol',1e-12);
            testCase.verifyEqual(basis'*basis,eye(3),'AbsTol',1e-12);
            for pole=[1 -1]
                poleBasis=msp.WorldSurface.localBasis(frame*[0;0;pole],world,time);
                testCase.verifyTrue(all(isfinite(poleBasis(:))));
                testCase.verifyEqual(poleBasis'*poleBasis,eye(3),'AbsTol',1e-12);
            end
        end

        function albedoNeverDeterminesSurfaceClassification(testCase)
            folder=testCase.tempFolder();
            % Every pixel is blue, but the independent mask declares land.
            image=zeros(3,5,3,'uint8'); image(:,:,3)=255;
            imwrite(image,fullfile(folder,'map.png'));
            imwrite(ones(3,5,'uint8'),fullfile(folder,'mask.png'));
            surface=testCase.surface(folder);
            [types,colors]=msp.WorldSurface.sampleFixed([1 0;0 1;0 0],surface);
            testCase.verifyEqual(types,["land" "land"]);
            testCase.verifyEqual(colors,[0 0;0 0;1 1]);
        end

        function polesLongitudeOffsetAndMapRowsUseTheSameUVConvention(testCase)
            folder=testCase.tempFolder();
            image=zeros(3,5,3,'uint8');
            image(1,:,1)=255; image(3,:,3)=255;
            image(2,1:2,2)=255; image(2,3:4,1)=255;
            image(:,5,:)=image(:,1,:);
            mask=ones(3,5,'uint8'); mask(1,:)=2; mask(3,:)=0;
            imwrite(image,fullfile(folder,'map.png')); imwrite(mask,fullfile(folder,'mask.png'));
            surface=testCase.surface(folder);
            [types,colors]=msp.WorldSurface.sampleFixed([0 0;0 0;1 -1],surface);
            testCase.verifyEqual(types,["ice" "ocean"]);
            testCase.verifyEqual(colors,[1 0;0 0;0 1]);
            texture=msp.WorldSurface.texture(surface);
            testCase.verifyEqual(reshape(texture(1,513,:),3,1),[0;0;1]);
            testCase.verifyEqual(reshape(texture(end,513,:),3,1),[1;0;0]);
            testCase.verifyEqual(texture(:,1,:),texture(:,end,:));
            surface.LongitudeOffsetDeg=90;
            [~,atZero]=msp.WorldSurface.sampleFixed([1;0;0],surface);
            testCase.verifyEqual(atZero,[0;1;0]);
            surface.LongitudeOffsetDeg=0;
            [~,unshifted]=msp.WorldSurface.sampleFixed([1;0;0],surface);
            testCase.verifyEqual(unshifted,[1;0;0]);
        end

        function absolutePathsSeparateCachesAndReloadReplacesCachedPixels(testCase)
            first=testCase.tempFolder(); second=testCase.tempFolder();
            red=zeros(3,5,3,'uint8'); red(:,:,1)=255;
            green=zeros(3,5,3,'uint8'); green(:,:,2)=255;
            imwrite(red,fullfile(first,'map.png')); imwrite(green,fullfile(second,'map.png'));
            a=testCase.surface(first); a.SurfaceMask="";
            b=testCase.surface(second); b.SurfaceMask="";
            [~,colorA]=msp.WorldSurface.sampleFixed([1;0;0],a);
            [~,colorB]=msp.WorldSurface.sampleFixed([1;0;0],b);
            testCase.verifyEqual(colorA,[1;0;0]); testCase.verifyEqual(colorB,[0;1;0]);
            imwrite(green,fullfile(first,'map.png'));
            [~,stillCached]=msp.WorldSurface.sampleFixed([1;0;0],a);
            testCase.verifyEqual(stillCached,colorA);
            msp.WorldSurface.clearCache();
            [~,reloaded]=msp.WorldSurface.sampleFixed([1;0;0],a);
            testCase.verifyEqual(reloaded,colorB);
        end

        function integerAlbedoInterpolatesIndependentlyOfTheMask(testCase)
            folder=testCase.tempFolder();
            pixels=zeros(3,5,3,'uint8');
            pixels(:,3,1)=255;
            pixels(:,4,3)=255;
            imwrite(pixels,fullfile(folder,'map.png'));
            mask=ones(3,5,'uint8'); mask(:,4)=0;
            imwrite(mask,fullfile(folder,'mask.png'));
            surface=testCase.surface(folder);
            ray=[cosd(45);sind(45);0];
            [kind,rgb]=msp.WorldSurface.sampleFixed(ray,surface);
            testCase.verifyEqual(kind,"ocean");
            testCase.verifyEqual(rgb,[.5;0;.5],'AbsTol',1e-12);
            material=msp.WorldSurface.texture(surface,true);
            testCase.verifyClass(material,'uint8');
            testCase.verifyEqual(material(:,1,:),material(:,end,:));
        end

        function invalidClassificationIDsAreRejected(testCase)
            folder=testCase.tempFolder();
            imwrite(uint8(3*ones(3,5)),fullfile(folder,'mask.png'));
            surface=testCase.surface(folder); surface.AlbedoTexture="";
            testCase.verifyError(@()msp.WorldSurface.sampleFixed([1;0;0],surface),'msp:SurfaceResource');
        end

        function legacyWorldKeepsExactProceduralColors(testCase)
            world=msp.defaultWorld();
            testCase.verifyEqual(msp.WorldSurface.launchPosition(world,0),[world.Radius;0;0]);
            [kinds,colors]=msp.WorldSurface.sampleFixed([1 0 0;0 1 0;0 0 1]);
            testCase.verifyEqual(kinds,["land" "ocean" "ice"]);
            testCase.verifyEqual(colors(:,2),[.055;.20;.30],'AbsTol',1e-12);
            texture=msp.WorldSurface.texture();
            testCase.verifySize(texture,[513 1025 3]);
            testCase.verifyEqual(texture(:,1,:),texture(:,end,:));
        end
    end

    methods (Access=private)
        function folder=tempFolder(testCase)
            fixture=testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            folder=fixture.Folder;
            msp.WorldSurface.clearCache();
            testCase.addTeardown(@()msp.WorldSurface.clearCache());
        end
    end
    methods (Static,Access=private)
        function surface=surface(folder)
            surface=struct('AlbedoTexture',fullfile(folder,'map.png'), ...
                'SurfaceMask',fullfile(folder,'mask.png'),'Projection','equirectangular', ...
                'Fallback','solid','Color',[.3 .3 .3],'SurfaceType','land','LongitudeOffsetDeg',0);
        end
    end
end
