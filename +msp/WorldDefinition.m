classdef WorldDefinition
    %WORLDDEFINITION Read and validate data-only, versioned celestial systems.
    % SI units, one epoch and one right-handed inertial frame. Canonical body
    % positions/velocities are absolute in that frame. ParentId is only the
    % hierarchy used by the explicitly selected Kepler ephemeris provider.
    methods (Static)
        function system = load(file)
            file = msp.WorldDefinition.text(file,'world file');
            if ~isfile(file), error('msp:InvalidWorldFile','World file does not exist: %s',file); end
            file = msp.WorldDefinition.absoluteFile(file);
            try
                raw = jsondecode(fileread(file));
            catch ex
                error('msp:InvalidWorldFile','Cannot read %s: %s',file,ex.message);
            end
            try
                msp.WorldSurface.clearCache();
                system = msp.WorldDefinition.normalize(raw,fileparts(file),true);
                system.SourceFile = file;
            catch ex
                error('msp:InvalidWorldFile','Invalid world %s: %s',file,ex.message);
            end
        end

        function system = loadStartup()
            root = fileparts(fileparts(mfilename('fullpath')));
            startupFile = fullfile(root,'config','startup.json');
            try
                config = jsondecode(fileread(startupFile));
                msp.WorldDefinition.object(config,'startup');
                relative = msp.WorldDefinition.text(msp.WorldDefinition.required(config,'WorldFile','startup'),'startup.WorldFile');
                if msp.WorldDefinition.isAbsolute(relative), file = relative;
                else, file = fullfile(fileparts(startupFile),relative); end
                system = msp.WorldDefinition.load(file);
            catch ex
                error('msp:InvalidWorldFile','Cannot load startup world from %s: %s',startupFile,ex.message);
            end
        end

        function system = validate(system)
            % Revalidate an embedded canonical definition without disk reads.
            % Snapshots must preserve the definition, not reload a changed file.
            source = "";
            if isstruct(system) && isscalar(system) && isfield(system,'SourceFile')
                source = msp.WorldDefinition.text(system.SourceFile,'SourceFile',true);
            end
            system = msp.WorldDefinition.normalize(system,"",false);
            system.SourceFile = source;
        end

        function world = flightWorld(system)
            system = msp.WorldDefinition.validate(system);
            body = system.Bodies(find(string({system.Bodies.Id})==system.HomeBodyId,1));
            world = struct('Name',body.Name,'Radius',body.Radius,'Mu',body.Mu, ...
                'AtmosphereHeight',body.Atmosphere.Height, ...
                'SeaLevelDensity',body.Atmosphere.SeaLevelDensity, ...
                'ScaleHeight',body.Atmosphere.ScaleHeight, ...
                'RotationRate',norm(body.Rotation.AngularVelocity), ...
                'TargetAltitude',system.Launch.TargetAltitude, ...
                'Description',system.Name,'System',system,'BodyId',body.Id, ...
                'Rotation',body.Rotation,'Surface',body.Surface,'Launch',system.Launch);
        end
    end

    methods (Static,Access=private)
        function system = normalize(raw,base,checkResources)
            msp.WorldDefinition.object(raw,'world');
            version = msp.WorldDefinition.number(msp.WorldDefinition.required(raw,'SchemaVersion','world'),'SchemaVersion',1,1);
            id = msp.WorldDefinition.identifier(msp.WorldDefinition.required(raw,'Id','world'),'Id');
            name = msp.WorldDefinition.text(msp.WorldDefinition.required(raw,'Name','world'),'Name');
            units = msp.WorldDefinition.text(msp.WorldDefinition.required(raw,'Units','world'),'Units');
            if units~="SI", error('msp:InvalidWorldDefinition','Units must be SI.'); end
            epoch = msp.WorldDefinition.required(raw,'Epoch','world'); msp.WorldDefinition.object(epoch,'Epoch');
            epoch.JulianDate = msp.WorldDefinition.number(msp.WorldDefinition.required(epoch,'JulianDate','Epoch'),'Epoch.JulianDate',0,Inf);
            epoch.TimeScale = msp.WorldDefinition.text(msp.WorldDefinition.required(epoch,'TimeScale','Epoch'),'Epoch.TimeScale');
            if epoch.TimeScale~="TDB", error('msp:InvalidWorldDefinition','Epoch.TimeScale must be TDB; time-scale conversions are not implicit.'); end
            frame = msp.WorldDefinition.required(raw,'Frame','world'); msp.WorldDefinition.object(frame,'Frame');
            frame.Id = msp.WorldDefinition.identifier(msp.WorldDefinition.required(frame,'Id','Frame'),'Frame.Id');
            frame.Description = msp.WorldDefinition.text(msp.WorldDefinition.required(frame,'Description','Frame'),'Frame.Description');
            dynamics = msp.WorldDefinition.required(raw,'Dynamics','world'); msp.WorldDefinition.object(dynamics,'Dynamics');
            dynamics.Ephemeris = msp.WorldDefinition.text(msp.WorldDefinition.required(dynamics,'Ephemeris','Dynamics'),'Dynamics.Ephemeris');
            dynamics.SpacecraftGravity = msp.WorldDefinition.text(msp.WorldDefinition.required(dynamics,'SpacecraftGravity','Dynamics'),'Dynamics.SpacecraftGravity');
            isKepler=dynamics.Ephemeris=="kepler" && dynamics.SpacecraftGravity=="home-central";
            isNBody=dynamics.Ephemeris=="nbody" && dynamics.SpacecraftGravity=="nbody";
            if ~isKepler && ~isNBody
                error('msp:UnsupportedWorldDynamics','Dynamics must pair kepler/home-central or nbody/nbody.');
            end
            numerics=struct('EphemerisStepSeconds',10,'PrecomputeSeconds',21600);
            if isfield(raw,'Numerics')
                msp.WorldDefinition.object(raw.Numerics,'Numerics');
                fields=fieldnames(raw.Numerics);
                for k=1:numel(fields), numerics.(fields{k})=raw.Numerics.(fields{k}); end
            end
            numerics.EphemerisStepSeconds=msp.WorldDefinition.number( ...
                numerics.EphemerisStepSeconds,'Numerics.EphemerisStepSeconds',.01,600);
            numerics.PrecomputeSeconds=msp.WorldDefinition.number( ...
                numerics.PrecomputeSeconds,'Numerics.PrecomputeSeconds',0,604800);
            if isfield(numerics,'AutomaticStepsPerFrame')
                steps=msp.WorldDefinition.number(numerics.AutomaticStepsPerFrame,'Numerics.AutomaticStepsPerFrame',1,100);
                if steps~=fix(steps), error('msp:InvalidWorldDefinition','AutomaticStepsPerFrame must be integral.'); end
            end
            home = msp.WorldDefinition.identifier(msp.WorldDefinition.required(raw,'HomeBodyId','world'),'HomeBodyId');
            inputBodies = msp.WorldDefinition.required(raw,'Bodies','world');
            if isstruct(inputBodies), inputBodies = num2cell(inputBodies); end
            if ~iscell(inputBodies) || isempty(inputBodies) || numel(inputBodies)>64
                error('msp:InvalidWorldDefinition','Bodies must contain 1 to 64 body objects.');
            end
            bodies = repmat(msp.WorldDefinition.bodyTemplate(),1,numel(inputBodies));
            for k=1:numel(inputBodies)
                bodies(k) = msp.WorldDefinition.body(inputBodies{k},k,base,checkResources);
            end
            ids = string({bodies.Id});
            if numel(unique(ids))~=numel(ids), error('msp:InvalidWorldDefinition','Bodies contain duplicate Id values.'); end
            if ~any(ids==home), error('msp:InvalidWorldDefinition','HomeBodyId does not identify a body.'); end
            parents = zeros(1,numel(bodies));
            for k=1:numel(bodies)
                if bodies(k).ParentId=="", continue; end
                parent = find(ids==bodies(k).ParentId,1);
                if isempty(parent), error('msp:InvalidWorldDefinition','Body %s has unknown ParentId %s.',ids(k),bodies(k).ParentId); end
                if parent==k, error('msp:InvalidWorldDefinition','Body %s cannot parent itself.',ids(k)); end
                parents(k)=parent;
            end
            if isKepler && nnz(parents==0)~=1
                error('msp:InvalidWorldDefinition','The Kepler provider requires exactly one root body.');
            end
            order = zeros(1,0); unresolved = 1:numel(bodies);
            while ~isempty(unresolved)
                ready = unresolved(parents(unresolved)==0 | ismember(parents(unresolved),order));
                if isempty(ready), error('msp:InvalidWorldDefinition','ParentId hierarchy contains a cycle.'); end
                order=[order ready]; unresolved=setdiff(unresolved,ready,'stable'); %#ok<AGROW>
            end
            for k=order
                bodies(k) = msp.WorldDefinition.initialState(bodies(k),inputBodies{k},parents(k),bodies,isKepler);
            end
            for k=1:numel(bodies)
                for j=k+1:numel(bodies)
                    if norm(bodies(k).InitialPosition-bodies(j).InitialPosition)<=bodies(k).Radius+bodies(j).Radius
                        error('msp:InvalidWorldDefinition','Bodies %s and %s overlap at the initial epoch.',ids(k),ids(j));
                    end
                end
            end
            launch = msp.WorldDefinition.required(raw,'Launch','world'); msp.WorldDefinition.object(launch,'Launch');
            launch.BodyId = msp.WorldDefinition.identifier(msp.WorldDefinition.required(launch,'BodyId','Launch'),'Launch.BodyId');
            if launch.BodyId~=home, error('msp:InvalidWorldDefinition','This flight model requires Launch.BodyId to equal HomeBodyId.'); end
            launch.LatitudeDeg = msp.WorldDefinition.number(msp.WorldDefinition.required(launch,'LatitudeDeg','Launch'),'Launch.LatitudeDeg',-90,90);
            launch.LongitudeDeg = msp.WorldDefinition.number(msp.WorldDefinition.required(launch,'LongitudeDeg','Launch'),'Launch.LongitudeDeg',-180,180);
            launch.Altitude = msp.WorldDefinition.number(msp.WorldDefinition.required(launch,'Altitude','Launch'),'Launch.Altitude',0,Inf);
            launch.TargetAltitude = msp.WorldDefinition.number(msp.WorldDefinition.required(launch,'TargetAltitude','Launch'),'Launch.TargetAltitude',eps,Inf);
            homeBody=bodies(ids==home);
            if launch.TargetAltitude<=homeBody.Atmosphere.Height
                error('msp:InvalidWorldDefinition','Launch.TargetAltitude must be above the home atmosphere.');
            end
            known={'SchemaVersion','Id','Name','Epoch','Frame','Units','HomeBodyId','Launch','Dynamics','Numerics','Bodies','SourceFile','Metadata'};
            metadata=msp.WorldDefinition.metadata(raw,known,'Metadata');
            system=struct('SchemaVersion',version,'Id',id,'Name',name,'Epoch',epoch,'Frame',frame, ...
                'Units',units,'HomeBodyId',home,'Launch',launch,'Dynamics',dynamics,'Numerics',numerics,'Bodies',bodies, ...
                'Metadata',metadata,'SourceFile',"");
        end

        function result = body(raw,index,base,checkResources)
            label=sprintf('Bodies(%d)',index); msp.WorldDefinition.object(raw,label);
            result=msp.WorldDefinition.bodyTemplate();
            result.Id=msp.WorldDefinition.identifier(msp.WorldDefinition.required(raw,'Id',label),label+".Id");
            result.Name=msp.WorldDefinition.text(msp.WorldDefinition.required(raw,'Name',label),label+".Name");
            result.ParentId=msp.WorldDefinition.text(msp.WorldDefinition.required(raw,'ParentId',label),label+".ParentId",true);
            if result.ParentId~="", result.ParentId=msp.WorldDefinition.identifier(result.ParentId,label+".ParentId"); end
            result.Kind=msp.WorldDefinition.text(msp.WorldDefinition.required(raw,'Kind',label),label+".Kind");
            result.Mu=msp.WorldDefinition.number(msp.WorldDefinition.required(raw,'Mu',label),label+".Mu",eps,Inf);
            result.Radius=msp.WorldDefinition.number(msp.WorldDefinition.required(raw,'Radius',label),label+".Radius",eps,Inf);
            result.Color=msp.WorldDefinition.vector(msp.WorldDefinition.required(raw,'Color',label),3,label+".Color")';
            if any(result.Color<0 | result.Color>1), error('msp:InvalidWorldDefinition','%s.Color must be RGB in [0,1].',label); end
            rotation=msp.WorldDefinition.required(raw,'Rotation',label); msp.WorldDefinition.object(rotation,label+".Rotation");
            rotation.Model=msp.WorldDefinition.text(msp.WorldDefinition.required(rotation,'Model',label+".Rotation"),label+".Rotation.Model");
            if rotation.Model~="uniform", error('msp:UnsupportedWorldDynamics','%s.Rotation.Model must be uniform.',label); end
            rotation.Quaternion=msp.WorldDefinition.vector(msp.WorldDefinition.required(rotation,'Quaternion',label+".Rotation"),4,label+".Rotation.Quaternion");
            if abs(norm(rotation.Quaternion)-1)>1e-6, error('msp:InvalidWorldDefinition','%s.Rotation.Quaternion must have unit norm.',label); end
            if abs(norm(rotation.Quaternion)-1)>8*eps
                rotation.Quaternion=rotation.Quaternion/norm(rotation.Quaternion);
            end
            rotation.AngularVelocity=msp.WorldDefinition.vector(msp.WorldDefinition.required(rotation,'AngularVelocity',label+".Rotation"),3,label+".Rotation.AngularVelocity");
            result.Rotation=rotation;
            atmosphere=msp.WorldDefinition.required(raw,'Atmosphere',label); msp.WorldDefinition.object(atmosphere,label+".Atmosphere");
            atmosphere.Height=msp.WorldDefinition.number(msp.WorldDefinition.required(atmosphere,'Height',label+".Atmosphere"),label+".Atmosphere.Height",0,Inf);
            atmosphere.SeaLevelDensity=msp.WorldDefinition.number(msp.WorldDefinition.required(atmosphere,'SeaLevelDensity',label+".Atmosphere"),label+".Atmosphere.SeaLevelDensity",0,Inf);
            atmosphere.ScaleHeight=msp.WorldDefinition.number(msp.WorldDefinition.required(atmosphere,'ScaleHeight',label+".Atmosphere"),label+".Atmosphere.ScaleHeight",eps,Inf);
            result.Atmosphere=atmosphere;
            surface=msp.WorldDefinition.required(raw,'Surface',label); msp.WorldDefinition.object(surface,label+".Surface");
            defaults=struct('AlbedoTexture',"",'SurfaceMask',"",'Projection',"equirectangular", ...
                'Fallback',"solid",'Color',result.Color,'SurfaceType',"land",'LongitudeOffsetDeg',0);
            names=fieldnames(defaults);
            for k=1:numel(names), if ~isfield(surface,names{k}), surface.(names{k})=defaults.(names{k}); end; end
            surface.Projection=msp.WorldDefinition.text(surface.Projection,label+".Surface.Projection");
            if surface.Projection~="equirectangular", error('msp:InvalidWorldDefinition','%s.Surface.Projection must be equirectangular.',label); end
            surface.Fallback=msp.WorldDefinition.text(surface.Fallback,label+".Surface.Fallback");
            if ~ismember(surface.Fallback,["legacy","solid"]), error('msp:InvalidWorldDefinition','%s.Surface.Fallback must be legacy or solid.',label); end
            surface.Color=msp.WorldDefinition.vector(surface.Color,3,label+".Surface.Color")';
            if any(surface.Color<0 | surface.Color>1), error('msp:InvalidWorldDefinition','%s.Surface.Color must be RGB in [0,1].',label); end
            surface.SurfaceType=msp.WorldDefinition.text(surface.SurfaceType,label+".Surface.SurfaceType");
            if ~ismember(surface.SurfaceType,["land","ocean","ice"]), error('msp:InvalidWorldDefinition','%s.Surface.SurfaceType is invalid.',label); end
            surface.LongitudeOffsetDeg=msp.WorldDefinition.number(surface.LongitudeOffsetDeg,label+".Surface.LongitudeOffsetDeg",-Inf,Inf);
            surface.AlbedoTexture=msp.WorldDefinition.asset(surface.AlbedoTexture,base,checkResources,label+".Surface.AlbedoTexture");
            surface.SurfaceMask=msp.WorldDefinition.asset(surface.SurfaceMask,base,checkResources,label+".Surface.SurfaceMask");
            if checkResources
                try
                    msp.WorldSurface.sampleFixed([1;0;0],surface);
                catch ex
                    error('msp:InvalidWorldDefinition','%s.Surface is invalid: %s',label,ex.message);
                end
            end
            result.Surface=surface;
            gravity=struct('ReferenceRadius',result.Radius,'J2',0,'Normalization',"unnormalized",'C',zeros(0),'S',zeros(0));
            if isfield(raw,'Gravity')
                msp.WorldDefinition.object(raw.Gravity,label+".Gravity"); fields=fieldnames(raw.Gravity);
                for k=1:numel(fields), gravity.(fields{k})=raw.Gravity.(fields{k}); end
            end
            gravity.ReferenceRadius=msp.WorldDefinition.number(gravity.ReferenceRadius,label+".Gravity.ReferenceRadius",eps,Inf);
            gravity.J2=msp.WorldDefinition.number(gravity.J2,label+".Gravity.J2",-Inf,Inf);
            gravity.Normalization=msp.WorldDefinition.text(gravity.Normalization,label+".Gravity.Normalization");
            if ~ismember(gravity.Normalization,["unnormalized","fully-normalized","schmidt-semi-normalized"])
                error('msp:InvalidWorldDefinition','%s.Gravity.Normalization is invalid.',label);
            end
            if ~isnumeric(gravity.C) || ~isnumeric(gravity.S) || ~isreal(gravity.C) || ~isreal(gravity.S) || ...
                    ~ismatrix(gravity.C) || ~ismatrix(gravity.S) || ~isequal(size(gravity.C),size(gravity.S)) || ...
                    any(~isfinite(gravity.C(:))) || any(~isfinite(gravity.S(:)))
                error('msp:InvalidWorldDefinition','%s.Gravity.C/S must be equally sized finite real coefficient matrices.',label);
            end
            if ~isempty(gravity.C) && (size(gravity.C,1)~=size(gravity.C,2) || ...
                    any(triu(gravity.C,1)~=0,'all') || any(triu(gravity.S,1)~=0,'all') || ...
                    any(gravity.S(:,1)~=0) || gravity.C(1,1)~=1)
                error('msp:InvalidWorldDefinition','%s.Gravity.C/S use square [degree+1,order+1] arrays: m>n entries and S(n,0) are zero; C(0,0)=1.',label);
            end
            result.Gravity=gravity;
            known={'Id','Name','ParentId','Kind','Mu','Radius','Color','Rotation','Atmosphere','Surface','Gravity','Orbit','InitialPosition','InitialVelocity','Metadata'};
            result.Metadata=msp.WorldDefinition.metadata(raw,known,label+".Metadata");
        end

        function body = initialState(body,raw,parent,bodies,checkConic)
            hasPosition=isfield(raw,'InitialPosition'); hasVelocity=isfield(raw,'InitialVelocity');
            if hasPosition || hasVelocity
                if ~hasPosition || ~hasVelocity || isfield(raw,'Orbit')
                    error('msp:InvalidWorldDefinition','Body %s requires both InitialPosition/InitialVelocity, without an ambiguous Orbit.',body.Id);
                end
                body.InitialPosition=msp.WorldDefinition.vector(raw.InitialPosition,3,body.Id+".InitialPosition");
                body.InitialVelocity=msp.WorldDefinition.vector(raw.InitialVelocity,3,body.Id+".InitialVelocity");
            else
                orbit=msp.WorldDefinition.required(raw,'Orbit',body.Id); msp.WorldDefinition.object(orbit,body.Id+".Orbit");
                type=msp.WorldDefinition.text(msp.WorldDefinition.required(orbit,'Type',body.Id+".Orbit"),body.Id+".Orbit.Type");
                if type=="cartesian"
                    frame=msp.WorldDefinition.text(msp.WorldDefinition.required(orbit,'Frame',body.Id+".Orbit"),body.Id+".Orbit.Frame");
                    r=msp.WorldDefinition.vector(msp.WorldDefinition.required(orbit,'Position',body.Id+".Orbit"),3,body.Id+".Orbit.Position");
                    v=msp.WorldDefinition.vector(msp.WorldDefinition.required(orbit,'Velocity',body.Id+".Orbit"),3,body.Id+".Orbit.Velocity");
                    if frame=="parent"
                        if parent==0, error('msp:InvalidWorldDefinition','Root body %s cannot use parent-relative Orbit.',body.Id); end
                        r=r+bodies(parent).InitialPosition; v=v+bodies(parent).InitialVelocity;
                    elseif frame~="inertial"
                        error('msp:InvalidWorldDefinition','Body %s Orbit.Frame must be inertial or parent.',body.Id);
                    end
                elseif type=="keplerian"
                    if parent==0, error('msp:InvalidWorldDefinition','Root body %s cannot use Kepler elements.',body.Id); end
                    [r,v]=msp.WorldDefinition.fromElements(orbit,bodies(parent).Mu+body.Mu,body.Id);
                    r=r+bodies(parent).InitialPosition; v=v+bodies(parent).InitialVelocity;
                else
                    error('msp:InvalidWorldDefinition','Body %s Orbit.Type must be cartesian or keplerian.',body.Id);
                end
                body.InitialPosition=r; body.InitialVelocity=v;
                body.Metadata.InitialOrbit=orbit;
            end
            if parent~=0 && checkConic
                r=body.InitialPosition-bodies(parent).InitialPosition;
                v=body.InitialVelocity-bodies(parent).InitialVelocity;
                if norm(r)<=body.Radius+bodies(parent).Radius
                    error('msp:InvalidWorldDefinition','Body %s overlaps its parent at the epoch.',body.Id);
                end
                if norm(cross(r,v))<=1e-12*norm(r)*max(1,norm(v))
                    error('msp:InvalidWorldDefinition','Body %s has degenerate radial initial orbit.',body.Id);
                end
                mu=body.Mu+bodies(parent).Mu;
                h=cross(r,v); eccentricity=norm(cross(v,h)/mu-r/norm(r));
                periapsis=dot(h,h)/mu/(1+eccentricity);
                if periapsis<=body.Radius+bodies(parent).Radius
                    error('msp:InvalidWorldDefinition','Body %s Kepler orbit intersects its parent.',body.Id);
                end
            end
        end

        function [r,v] = fromElements(orbit,mu,id)
            label=id+".Orbit";
            a=msp.WorldDefinition.number(msp.WorldDefinition.required(orbit,'SemiMajorAxis',label),label+".SemiMajorAxis",-Inf,Inf);
            e=msp.WorldDefinition.number(msp.WorldDefinition.required(orbit,'Eccentricity',label),label+".Eccentricity",0,Inf);
            i=msp.WorldDefinition.number(msp.WorldDefinition.required(orbit,'InclinationDeg',label),label+".InclinationDeg",0,180);
            node=msp.WorldDefinition.number(msp.WorldDefinition.required(orbit,'LongitudeAscendingNodeDeg',label),label+".LongitudeAscendingNodeDeg",-Inf,Inf);
            peri=msp.WorldDefinition.number(msp.WorldDefinition.required(orbit,'ArgumentPeriapsisDeg',label),label+".ArgumentPeriapsisDeg",-Inf,Inf);
            anomaly=msp.WorldDefinition.number(msp.WorldDefinition.required(orbit,'TrueAnomalyDeg',label),label+".TrueAnomalyDeg",-Inf,Inf);
            if a==0 || e==1 || (e<1 && a<0) || (e>1 && a>0)
                error('msp:InvalidWorldDefinition','%s has inconsistent a/e; use Cartesian state for a parabolic orbit.',label);
            end
            p=a*(1-e^2); denominator=1+e*cosd(anomaly);
            if denominator<=0, error('msp:InvalidWorldDefinition','%s anomaly is outside its conic branch.',label); end
            rotation=[cosd(node) -sind(node) 0;sind(node) cosd(node) 0;0 0 1] * ...
                [1 0 0;0 cosd(i) -sind(i);0 sind(i) cosd(i)] * ...
                [cosd(peri) -sind(peri) 0;sind(peri) cosd(peri) 0;0 0 1];
            r=rotation*(p/denominator*[cosd(anomaly);sind(anomaly);0]);
            v=rotation*(sqrt(mu/p)*[-sind(anomaly);e+cosd(anomaly);0]);
        end

        function asset = asset(value,base,checkResources,label)
            asset=msp.WorldDefinition.text(value,label,true);
            if asset=="", return; end
            if ~msp.WorldDefinition.isAbsolute(asset)
                if base=="", error('msp:InvalidWorldDefinition','%s must be absolute in an embedded definition.',label); end
                asset=string(fullfile(base,asset));
            end
            if checkResources
                if ~isfile(asset), error('msp:InvalidWorldDefinition','%s does not exist: %s',label,asset); end
                try
                    info=imfinfo(asset);
                    if numel(info)~=1 || info.Width<2 || info.Height<2
                        error('msp:InvalidWorldDefinition','Image must be a single frame of at least 2 by 2 pixels.');
                    end
                catch ex
                    error('msp:InvalidWorldDefinition','%s is not a supported image: %s',label,ex.message);
                end
                asset=msp.WorldDefinition.absoluteFile(asset);
            end
        end

        function file = absoluteFile(file)
            % Resolve an existing file without querying filesystem permissions.
            if ~msp.WorldDefinition.isAbsolute(file), file=string(fullfile(pwd,file)); end
            [folder,name,extension]=fileparts(file);
            location=what(char(folder));
            if isempty(location), error('msp:InvalidWorldDefinition','Cannot resolve directory: %s',folder); end
            file=string(fullfile(location(1).path,name+extension));
        end

        function result = bodyTemplate()
            result=struct('Id',"",'Name',"",'ParentId',"",'Kind',"",'Mu',0,'Radius',0, ...
                'InitialPosition',zeros(3,1),'InitialVelocity',zeros(3,1),'Rotation',struct(), ...
                'Atmosphere',struct(),'Surface',struct(),'Gravity',struct(),'Color',zeros(1,3),'Metadata',struct());
        end

        function metadata = metadata(raw,known,label)
            metadata=struct();
            if isfield(raw,'Metadata'), msp.WorldDefinition.object(raw.Metadata,label); metadata=raw.Metadata; end
            unknown=setdiff(fieldnames(raw),known);
            for k=1:numel(unknown), metadata.(unknown{k})=raw.(unknown{k}); end
        end

        function value = required(raw,name,label)
            if ~isfield(raw,name), error('msp:InvalidWorldDefinition','%s.%s is required.',label,name); end
            value=raw.(name);
        end

        function object(value,label)
            if ~isstruct(value) || ~isscalar(value), error('msp:InvalidWorldDefinition','%s must be an object.',label); end
        end

        function value = text(value,label,emptyAllowed)
            if nargin<3, emptyAllowed=false; end
            if ~(ischar(value) && (isrow(value) || isempty(value))) && ~(isstring(value) && isscalar(value))
                error('msp:InvalidWorldDefinition','%s must be text.',label);
            end
            value=string(value);
            if ismissing(value) || (~emptyAllowed && strlength(value)==0)
                error('msp:InvalidWorldDefinition','%s cannot be empty.',label);
            end
        end

        function value = identifier(value,label)
            value=msp.WorldDefinition.text(value,label);
            if isempty(regexp(char(value),'^[A-Za-z][A-Za-z0-9_-]*$','once'))
                error('msp:InvalidWorldDefinition','%s must be a stable ASCII identifier.',label);
            end
        end

        function value = number(value,label,lower,upper)
            if ~isnumeric(value) || ~isreal(value) || ~isscalar(value) || ~isfinite(value) || value<lower || value>upper
                error('msp:InvalidWorldDefinition','%s must be a finite scalar in [%g,%g].',label,lower,upper);
            end
            value=double(value);
        end

        function value = vector(value,count,label)
            if ~isnumeric(value) || ~isreal(value) || ~isvector(value) || numel(value)~=count || any(~isfinite(value(:)))
                error('msp:InvalidWorldDefinition','%s must contain %d finite real numbers.',label,count);
            end
            value=double(value(:));
        end

        function yes = isAbsolute(path)
            yes=~isempty(regexp(char(path),'^(/|[A-Za-z]:[\\/]|\\\\)','once'));
        end
    end
end
