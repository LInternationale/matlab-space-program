classdef MapOrbitTable
    % Uniform heliocentric SI state samples supplied by an external world.
    methods (Static)
        function table=load(system)
            table=struct();
            if ~isfield(system,'SourceFile') || ~isfield(system,'Metadata') || ...
                    ~isfield(system.Metadata,'MapEphemerisFile'), return; end
            file=fullfile(fileparts(system.SourceFile),system.Metadata.MapEphemerisFile);
            if ~isfile(file), return; end
            data=load(file,'epochJD','orbits');
            if data.epochJD==system.Epoch.JulianDate, table=data.orbits; end
        end

        function [times,positions]=arc(series,first,last)
            % Retain real interior knots. Hermite-interpolate just the window
            % boundaries, including the current instant shared by both arcs.
            start=double(series.start); step=double(series.step);
            bounds=([first last]-start)/step;
            n=size(series.states,2);
            if bounds(1)<0 || bounds(2)>n-1
                times=[]; positions=[]; return;
            end
            indices=min(floor(bounds),n-2);
            u=bounds-indices;
            a=series.states(:,indices+1); b=series.states(:,indices+2);
            ends=(1-u).^2.*((1+2*u).*a(1:3,:)+step*u.*a(4:6,:)) ...
                +u.^2.*((3-2*u).*b(1:3,:)+step*(u-1).*b(4:6,:));
            knots=floor(bounds(1))+1:ceil(bounds(2))-1;
            interior=start+step*knots;
            inside=interior>first & interior<last;
            knots=knots(inside);
            times=[first interior(inside) last];
            positions=[ends(:,1) series.states(1:3,knots+1) ends(:,2)];
        end
    end
end
