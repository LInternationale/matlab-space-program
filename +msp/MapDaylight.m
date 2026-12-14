classdef MapDaylight < handle
    % Shade equirectangular albedo in body-fixed coordinates.
    properties (Access=private)
        Mesh
        Albedo
        CosLatitude
        SinLatitude
        CosLongitude
        SinLongitude
        TwilightWidth
        LastDirection = []
        LastOffset = NaN
    end
    methods
        function obj=MapDaylight(mesh,hasAtmosphere)
            obj.Mesh=mesh; obj.Albedo=mesh.CData;
            latitude=linspace(-90,90,size(obj.Albedo,1))';
            longitude=linspace(-180,180,size(obj.Albedo,2));
            obj.CosLatitude=single(cosd(latitude)); obj.SinLatitude=single(sind(latitude));
            obj.CosLongitude=single(cosd(longitude)); obj.SinLongitude=single(sind(longitude));
            % Visual half-width of the twilight band in solar elevation.
            degrees=.8; if hasAtmosphere, degrees=7; end
            obj.TwilightWidth=single(sind(degrees));
            mesh.FaceLighting='none';
        end

        function update(obj,toStar,radius)
            distance=norm(toStar);
            if distance<=radius, return; end
            direction=toStar(:)/distance; offset=radius/distance;
            tolerance=min(.004,double(obj.TwilightWidth)/10);
            if ~isempty(obj.LastDirection) && norm(direction-obj.LastDirection)+abs(offset-obj.LastOffset)<tolerance
                return;
            end
            horizontal=obj.CosLongitude*single(direction(1))+obj.SinLongitude*single(direction(2));
            vertical=obj.SinLatitude*single(direction(3))-single(offset);
            result=zeros(size(obj.Albedo),'like',obj.Albedo);
            % Work in strips to bound scratch memory even for the 4K globe.
            for first=1:128:size(result,1)
                rows=first:min(first+127,size(result,1));
                incidence=obj.CosLatitude(rows)*horizontal+vertical(rows);
                blend=max(0,min(1,.5+incidence/(2*obj.TwilightWidth)));
                blend=blend.^2.*(3-2*blend);
                brightness=.07+.93*blend.*(.55+.45*max(0,incidence));
                result(rows,:,:)=single(obj.Albedo(rows,:,:)).*brightness;
            end
            obj.Mesh.CData=result;
            obj.LastDirection=direction; obj.LastOffset=offset;
        end
    end
end
