classdef PropulsionInstruments < handle
    %PROPULSIONINSTRUMENTS Native vector meters, updated without replotting.
    properties (Access=private)
        Ax
        ThrottleBar
        FuelBar
        ThrottleText
        FuelText
        DeltaText
        MassText
        LastValues = []
    end
    methods
        function obj=PropulsionInstruments(ax,designAxes)
            obj.Ax=ax;
            c=msp.palette();
            cla(ax);
            if nargin<2 || ~designAxes
                hold(ax,'on'); ax.XLim=[0 1]; ax.YLim=[0 1]; ax.Visible='off';
            end
            ax.Toolbar.Visible='off'; ax.Interactions=[];
            for y=[.7 .38]
                patch(ax,[0 1 1 0],[y y y+.055 y+.055],c.border,'EdgeColor','none');
            end
            obj.ThrottleBar=patch(ax,[0 0 0 0],[.7 .7 .755 .755],c.primary,'EdgeColor','none');
            obj.FuelBar=patch(ax,[0 1 1 0],[.38 .38 .435 .435],c.secondary,'EdgeColor','none');
            labelColor=[.70 .77 .83];
            text(ax,0,.88,'油门  /  THROTTLE','Color',labelColor,'FontSize',12);
            text(ax,0,.56,'当前级燃料  /  FUEL','Color',labelColor,'FontSize',12);
            obj.ThrottleText=text(ax,1,.88,'0%','Color',c.primary,'HorizontalAlignment','right','FontSize',17,'FontName','Menlo');
            obj.FuelText=text(ax,1,.56,'100%','Color',c.secondary,'HorizontalAlignment','right','FontSize',17,'FontName','Menlo');
            obj.DeltaText=text(ax,0,.16,'Δv —','Color',labelColor,'FontSize',13);
            obj.MassText=text(ax,1,.16,'质量 —','Color',labelColor,'HorizontalAlignment','right','FontSize',13);
        end
        function update(obj,s)
            th=max(0,min(1,s.State.throttle));
            fu=max(0,min(1,s.Telemetry.fuelFraction));
            values=[th fu round(s.Telemetry.deltaV) round(s.Telemetry.mass/10)];
            if isequal(values,obj.LastValues), return; end
            obj.LastValues=values;
            obj.ThrottleBar.XData=[0 th th 0]; obj.FuelBar.XData=[0 fu fu 0];
            obj.ThrottleText.String=sprintf('%.0f%%',100*th);
            obj.FuelText.String=sprintf('%.0f%%',100*fu);
            obj.DeltaText.String=sprintf('Δv  %.0f m/s',s.Telemetry.deltaV);
            obj.MassText.String=sprintf('质量  %.2f t',s.Telemetry.mass/1000);
        end
    end
end
