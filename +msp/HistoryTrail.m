classdef HistoryTrail < handle
    %HISTORYTRAIL Time-clipped, non-pickable native fading polyline.
    % Per-vertex opacity uses native patch edge interpolation:
    % https://www.mathworks.com/help/matlab/ref/matlab.graphics.primitive.patch-properties.html
    properties (SetAccess=private)
        Graphic
    end
    methods
        function obj=HistoryTrail(parent,color,tag)
            obj.Graphic=patch('Parent',parent,'Vertices',nan(2,3),'Faces',[1 2], ...
                'FaceColor','none','EdgeColor',color,'LineWidth',1.25, ...
                'EdgeAlpha','interp','FaceVertexAlphaData',[0;0], ...
                'AlphaDataMapping','none','HitTest','off','PickableParts','none', ...
                'Tag',tag,'Visible','off');
        end

        function update(obj,points,times,now,duration)
            times=times(:)';
            valid=all(isfinite(points),1) & isfinite(times) & times<=now & times>=now-duration;
            points=points(:,valid); times=times(valid);
            if numel(times)<2 || duration<=0, obj.reset(); return; end
            [times,indices]=unique(times); points=points(:,indices);
            if numel(times)<2, obj.reset(); return; end
            opacity=.65*max(0,min(1,(times-(now-duration))/duration)).^1.7;
            count=numel(times);
            set(obj.Graphic,'Vertices',points','Faces',[(1:count-1)' (2:count)'], ...
                'FaceVertexAlphaData',opacity(:),'Visible','on', ...
                'UserData',struct('Kind',"orbit-history",'Times',times,'Duration',duration));
        end

        function reset(obj)
            if ~isgraphics(obj.Graphic), return; end
            set(obj.Graphic,'Vertices',nan(2,3),'Faces',[1 2], ...
                'FaceVertexAlphaData',[0;0],'Visible','off');
        end

        function delete(obj)
            if isgraphics(obj.Graphic), delete(obj.Graphic); end
        end
    end
end
