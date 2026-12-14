classdef ReferenceFrame
    %REFERENCEFRAME Navigation origins for an uninterrupted N-body trajectory.
    % State vectors and gravity always remain in the translating home frame.
    % SOIs select the displayed/local orbital frame, never the gravity sources.
    methods (Static)
        function id=homeId(world)
            id="home";
            if isfield(world,'BodyId'), id=string(world.BodyId); end
        end

        function regions=regions(world,time,states)
            homeId=msp.ReferenceFrame.homeId(world);
            template=struct('Id',homeId,'ParentId',"",'Center',zeros(3,1), ...
                'Velocity',zeros(3,1),'Radius',Inf,'Depth',0);
            regions=template;
            if ~isfield(world,'System'), return; end
            bodies=world.System.Bodies; ids=string({bodies.Id});
            home=find(ids==homeId,1);
            if nargin>=3
                % Renderers consume the snapshot's authoritative celestial
                % samples, including preview states and injected fixtures.
                [found,order]=ismember(ids,string({states.Id}));
                if ~all(found)
                    error('msp:InvalidReferenceBody','Celestial samples are missing a world body.');
                end
                positions=[states(order).Position]; velocities=[states(order).Velocity];
            elseif msp.GravityModel.isNBody(world)
                [positions,velocities]=msp.NBodyEphemeris.stateAt(world.System,time);
            else
                states=msp.CelestialEphemeris.stateAt(world.System,time);
                positions=[states.Position]; velocities=[states.Velocity];
            end
            centers=positions-positions(:,home);
            velocities=velocities-velocities(:,home);
            regions=repmat(template,1,numel(bodies));
            for k=1:numel(bodies)
                body=bodies(k); radius=Inf; depth=0;
                ancestor=body.ParentId;
                while ancestor~=""
                    index=find(ids==ancestor,1);
                    depth=depth+1; ancestor=bodies(index).ParentId;
                end
                if body.ParentId~=""
                    parent=find(ids==body.ParentId,1);
                    r0=body.InitialPosition-bodies(parent).InitialPosition;
                    v0=body.InitialVelocity-bodies(parent).InitialVelocity;
                    distance=norm(r0); mu=body.Mu+bodies(parent).Mu;
                    energy=dot(v0,v0)/2-mu/distance;
                    scale=norm(positions(:,k)-positions(:,parent));
                    % A bound, nonradial initial orbit has a stable scale.
                    % Open/radial trajectories use the current separation.
                    if energy<0 && norm(cross(r0,v0))>1e-10*distance*max(norm(v0),1)
                        scale=-mu/(2*energy);
                    end
                    radius=max(1.05*body.Radius,scale*(body.Mu/bodies(parent).Mu)^.4);
                end
                if isfield(body,'Metadata') && isfield(body.Metadata,'Navigation')
                    navigation=body.Metadata.Navigation;
                    if ~isstruct(navigation) || ~isscalar(navigation)
                        error('msp:InvalidNavigation','Body navigation metadata must be a scalar object.');
                    end
                    if isfield(navigation,'SphereOfInfluenceRadius')
                        radius=navigation.SphereOfInfluenceRadius;
                        if ~isnumeric(radius) || ~isreal(radius) || ~isscalar(radius) || ...
                                ~isfinite(radius) || radius<=body.Radius
                            error('msp:InvalidNavigation','SOI radius must be finite and larger than the body radius.');
                        end
                    end
                end
                regions(k)=struct('Id',body.Id,'ParentId',body.ParentId, ...
                    'Center',centers(:,k),'Velocity',velocities(:,k), ...
                    'Radius',radius,'Depth',depth);
            end
        end

        function id=select(world,time,position,previousId)
            id=msp.ReferenceFrame.homeId(world);
            if ~msp.GravityModel.isNBody(world), return; end
            if nargin<4 || strlength(string(previousId))==0, previousId=id; end
            regions=msp.ReferenceFrame.regions(world,time);
            ids=string({regions.Id}); previous=find(ids==string(previousId),1);
            if isempty(previous)
                error('msp:InvalidReferenceBody','Unknown navigation reference body.');
            end
            distances=vecnorm(position(:)-[regions.Center],2,1);
            radii=[regions.Radius]; depths=[regions.Depth];
            entered=distances<=.98*radii;
            retained=distances(previous)<=1.02*radii(previous);
            candidates=find(entered);
            if retained
                % Retain a sibling in its exit band, but enter a nested SOI.
                candidates=candidates(depths(candidates)>depths(previous));
                if isempty(candidates)
                    id=ids(previous);
                    if depths(previous)==0
                        roots=find(depths==0);
                        [~,order]=sort(ids(roots)); roots=roots(order);
                        gravity=[world.System.Bodies(roots).Mu]./max(distances(roots),1).^2;
                        [strongest,index]=max(gravity);
                        current=world.System.Bodies(previous).Mu/max(distances(previous),1)^2;
                        if strongest>1.05*current, id=ids(roots(index)); end
                    end
                    return;
                end
            end
            if isempty(candidates), candidates=find(depths==0); end
            candidates=candidates(depths(candidates)==max(depths(candidates)));
            % Lexical ID breaks ties, independent of definition array order.
            [~,order]=sort(ids(candidates)); candidates=candidates(order);
            score=distances(candidates)./radii(candidates);
            if all(depths(candidates)==0)
                score=-[world.System.Bodies(candidates).Mu]./max(distances(candidates),1).^2;
            end
            [~,best]=min(score); id=ids(candidates(best));
        end

        function reference=describe(world,time,position,velocity,id)
            if nargin<5 || strlength(string(id))==0
                id=msp.ReferenceFrame.select(world,time,position,msp.ReferenceFrame.homeId(world));
            end
            id=string(id); regions=msp.ReferenceFrame.regions(world,time);
            index=find(string({regions.Id})==id,1);
            if isempty(index), error('msp:InvalidReferenceBody','Unknown navigation reference body.'); end
            region=regions(index); physical=world;
            if isfield(world,'System')
                body=world.System.Bodies(index);
                physical=struct('Name',body.Name,'Radius',body.Radius,'Mu',body.Mu, ...
                    'AtmosphereHeight',body.Atmosphere.Height, ...
                    'SeaLevelDensity',body.Atmosphere.SeaLevelDensity, ...
                    'ScaleHeight',body.Atmosphere.ScaleHeight,'Rotation',body.Rotation, ...
                    'Surface',body.Surface,'BodyId',body.Id);
            end
            relative=position(:)-region.Center;
            reference=struct('Id',id,'Name',string(physical.Name),'World',physical, ...
                'Position',relative,'Velocity',velocity(:)-region.Velocity, ...
                'Center',region.Center,'CenterVelocity',region.Velocity, ...
                'SOIRadius',region.Radius,'AirVelocity',region.Velocity+ ...
                    cross(msp.WorldSurface.angularVelocity(physical),relative));
        end

        function [reference,velocity]=navigation(snapshot)
            % Derive from State rather than trusting a potentially stale
            % cached Reference in callers that edit a snapshot for preview.
            s=snapshot.State; time=0;
            if isfield(s,'t'), time=s.t; end
            id=msp.ReferenceFrame.homeId(snapshot.World);
            if isfield(s,'referenceBodyId'), id=s.referenceBodyId;
            else, id=msp.ReferenceFrame.select(snapshot.World,time,s.r,id); end
            reference=msp.ReferenceFrame.describe(snapshot.World,time,s.r,s.v,id);
            velocity=reference.Velocity;
            if norm(reference.Position)-reference.World.Radius<reference.World.AtmosphereHeight
                velocity=s.v(:)-reference.AirVelocity;
            end
        end
    end
end
