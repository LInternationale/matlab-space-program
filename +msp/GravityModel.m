classdef GravityModel
    %GRAVITYMODEL Shared point-mass gravity in translating home-centred axes.
    % The home origin accelerates with the ephemeris; its acceleration must
    % be subtracted. Spacecraft are test particles and never alter ephemerides.
    methods (Static)
        function active=isNBody(world)
            active=isfield(world,'System') && isfield(world.System,'Dynamics') && ...
                isfield(world.System.Dynamics,'SpacecraftGravity') && ...
                string(world.System.Dynamics.SpacecraftGravity)=="nbody";
        end

        function acceleration=acceleration(world,time,r)
            r=r(:);
            if ~msp.GravityModel.isNBody(world)
                radius=max(norm(r),world.Radius*.5);
                acceleration=-world.Mu*r/radius^3;
                return;
            end
            [positions,~,accelerations]=msp.NBodyEphemeris.stateAt(world.System,time);
            bodies=world.System.Bodies;
            home=find(string({bodies.Id})==world.BodyId,1);
            displacement=positions-positions(:,home)-r;
            distances=vecnorm(displacement,2,1);
            % The physical surface is intercepted before a singular centre.
            distances=max(distances,.5*[bodies.Radius]);
            acceleration=sum(displacement.*([bodies.Mu]./distances.^3),2)-accelerations(:,home);
        end

        function environment=environment(world,time,r,bodyId)
            % Nearest surface unless an atmosphere is actually occupied.
            % All vectors use the same nonrotating home axes as the craft.
            if nargin<4, bodyId=""; end
            r=r(:);
            if ~msp.GravityModel.isNBody(world)
                id="home"; if isfield(world,'BodyId'), id=string(world.BodyId); end
                environment=msp.GravityModel.makeEnvironment(world,id,zeros(3,1),zeros(3,1),r);
                return;
            end
            bodies=world.System.Bodies;
            [positions,velocities]=msp.NBodyEphemeris.stateAt(world.System,time);
            ids=string({bodies.Id}); home=find(ids==world.BodyId,1);
            centers=positions-positions(:,home); velocities=velocities-velocities(:,home);
            relative=r-centers; altitudes=vecnorm(relative,2,1)-[bodies.Radius];
            if strlength(bodyId)>0
                selected=find(ids==bodyId,1);
                if isempty(selected), error('msp:InvalidBody','Unknown contact body.'); end
            else
                [~,selected]=min(altitudes);
                density=zeros(1,numel(bodies));
                atmospheres=[bodies.Atmosphere]; heights=[atmospheres.Height];
                for k=find(heights>0 & altitudes<heights)
                    density(k)=msp.GravityModel.density(altitudes(k),heights(k), ...
                        atmospheres(k).SeaLevelDensity,atmospheres(k).ScaleHeight);
                end
                if any(density>0), [~,selected]=max(density); end
            end
            b=bodies(selected);
            local=struct('Name',b.Name,'Radius',b.Radius,'Mu',b.Mu, ...
                'AtmosphereHeight',b.Atmosphere.Height,'SeaLevelDensity',b.Atmosphere.SeaLevelDensity, ...
                'ScaleHeight',b.Atmosphere.ScaleHeight,'Rotation',b.Rotation,'Surface',b.Surface);
            environment=msp.GravityModel.makeEnvironment(local,b.Id,centers(:,selected), ...
                velocities(:,selected),relative(:,selected));
        end

        function hit=firstContact(world,t0,r0,t1,r1)
            % Segment/swept moving-sphere intersection, including crossings
            % whose two endpoints are both outside the same body.
            hit=struct('Fraction',Inf,'BodyId',"");
            if msp.GravityModel.isNBody(world)
                bodies=world.System.Bodies; ids=string({bodies.Id});
                home=find(ids==world.BodyId,1);
                p0=msp.NBodyEphemeris.stateAt(world.System,t0);
                p1=msp.NBodyEphemeris.stateAt(world.System,t1);
                p0=p0-p0(:,home); p1=p1-p1(:,home); radii=[bodies.Radius];
            else
                p0=zeros(3,1); p1=p0; radii=world.Radius;
                ids="home"; if isfield(world,'BodyId'), ids=string(world.BodyId); end
            end
            for k=1:numel(radii)
                relative=r0(:)-p0(:,k); d=r1(:)-p1(:,k)-relative;
                a=dot(d,d); b=2*dot(relative,d); c=dot(relative,relative)-radii(k)^2;
                fraction=Inf;
                if c < -max(1e-6,1e-12*radii(k)^2)
                    fraction=0;
                elseif a>0
                    discriminant=b*b-4*a*c;
                    if discriminant>=0
                        entry=(-b-sqrt(discriminant))/(2*a);
                        if entry>=-1e-10 && entry<=1 && b<0, fraction=max(0,entry); end
                    end
                end
                if fraction<hit.Fraction, hit=struct('Fraction',fraction,'BodyId',ids(k)); end
            end
        end

        function clearance=surfaceClearance(world,time,r)
            if ~msp.GravityModel.isNBody(world), clearance=norm(r)-world.Radius; return; end
            bodies=world.System.Bodies;
            home=find(string({bodies.Id})==world.BodyId,1);
            positions=msp.NBodyEphemeris.stateAt(world.System,time);
            clearance=min(vecnorm(r(:)-(positions-positions(:,home)),2,1)-[bodies.Radius]);
        end

        function step=stepLimit(world,time,r,v)
            % Resolve both gravitational curvature and rapid relative transit.
            [positions,velocities]=msp.NBodyEphemeris.stateAt(world.System,time);
            bodies=world.System.Bodies; home=find(string({bodies.Id})==world.BodyId,1);
            distance=vecnorm(r(:)-(positions-positions(:,home)),2,1);
            speed=vecnorm(v(:)-(velocities-velocities(:,home)),2,1);
            step=min([.02*sqrt(distance.^3./[bodies.Mu]),.05*distance./max(speed,1)]);
            if step<1e-8
                error('msp:IntegrationStepSize','当前近天体运动需要小于 10 ns 的积分步长。');
            end
        end

        function value=density(altitude,height,seaLevel,scale)
            if height<=0 || altitude>=height, value=0; return; end
            altitude=max(0,altitude);
            value=seaLevel*exp(-altitude/scale);
            x=max(0,min(1,(altitude/height-.8)/.2));
            value=value*(1-3*x*x+2*x*x*x);
        end
    end

    methods (Static,Access=private)
        function environment=makeEnvironment(world,id,center,velocity,relative)
            altitude=norm(relative)-world.Radius;
            air=velocity+cross(msp.WorldSurface.angularVelocity(world),relative);
            rho=msp.GravityModel.density(altitude,world.AtmosphereHeight,world.SeaLevelDensity,world.ScaleHeight);
            environment=struct('BodyId',string(id),'World',world,'Position',center, ...
                'Velocity',velocity,'RelativePosition',relative,'AirVelocity',air, ...
                'Altitude',altitude,'Density',rho);
        end
    end
end
