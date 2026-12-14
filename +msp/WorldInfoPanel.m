classdef WorldInfoPanel < handle
    %WORLDINFOPANEL Read-only celestial atlas; no configuration inputs.
    properties (SetAccess=private)
        Grid
        BodySelector
        Details
    end
    properties (Access=private)
        System
        World
        NameLabel
        WorldTitle
        OnSelect
    end
    methods
        function obj=WorldInfoPanel(parent,onSelect,app)
            if nargin<3, app=[]; end
            if nargin<2, onSelect=[]; end
            obj.OnSelect=onSelect;
            if isempty(app)
                obj.Grid=uigridlayout(parent,[4 1]);
                obj.Grid.RowHeight={28,32,30,'1x'};
                obj.Grid.Padding=[12 12 12 12]; obj.Grid.RowSpacing=10;
                obj.WorldTitle=uilabel(obj.Grid,'Text','星系档案','FontSize',17, ...
                    'FontWeight','bold','FontColor',msp.palette().primary);
                obj.BodySelector=uidropdown(obj.Grid,'Items',{'主星'},'ItemsData',{'home'}, ...
                    'Tag','msp-world-body','ValueChangedFcn',@(~,~)obj.selectBody());
                obj.NameLabel=uilabel(obj.Grid,'Text','主星','FontWeight','bold','FontSize',16);
                obj.Details=uitextarea(obj.Grid,'Editable','off','Tag','msp-world-facts', ...
                    'FontSize',13,'Value',{'天体资料'});
            else
                obj.Grid=app.AtlasGrid;
                obj.WorldTitle=app.AtlasWorldTitle;
                obj.BodySelector=app.AtlasBodySelector;
                obj.NameLabel=app.AtlasNameLabel;
                obj.Details=app.AtlasDetails;
            end
        end

        function selectBody(obj,onSelect)
            if nargin<2, onSelect=obj.OnSelect; end
            obj.describe();
            if ~isempty(onSelect), onSelect(); end
        end

        function setWorld(obj,world)
            obj.World=world;
            obj.BodySelector.ItemsData={};
            if isfield(world,'System')
                obj.System=world.System;
                obj.WorldTitle.Text=char(obj.System.Name);
                obj.BodySelector.Items=cellstr(string({obj.System.Bodies.Name}));
                obj.BodySelector.ItemsData=cellstr(string({obj.System.Bodies.Id}));
                obj.BodySelector.Value=char(obj.System.HomeBodyId);
            else
                obj.System=[];
                obj.WorldTitle.Text='星系档案';
                obj.BodySelector.Items={char(world.Name)};
                obj.BodySelector.ItemsData={'home'};
                obj.BodySelector.Value='home';
            end
            obj.describe();
        end

        function describe(obj)
            if isempty(obj.World), return; end
            if isempty(obj.System)
                w=obj.World; obj.NameLabel.Text=char(w.Name);
                lines=["半径  "+compose('%.1f km',w.Radius/1000); ...
                    "表面重力  "+compose('%.2f m/s²',w.Mu/w.Radius^2); ...
                    "大气高度  "+compose('%.1f km',w.AtmosphereHeight/1000)];
            else
                bodies=obj.System.Bodies;
                body=bodies(string({bodies.Id})==string(obj.BodySelector.Value));
                obj.NameLabel.Text=char(body.Name);
                rotationRate=norm(body.Rotation.AngularVelocity);
                period="无自转";
                if rotationRate>0, period=compose('%.2f h',2*pi/rotationRate/3600); end
                lines=["半径  "+compose('%.1f km',body.Radius/1000); ...
                    "表面重力  "+compose('%.2f m/s²',body.Mu/body.Radius^2); ...
                    "大气高度  "+compose('%.1f km',body.Atmosphere.Height/1000); ...
                    "自转周期  "+period];
                if strlength(string(body.ParentId))>0
                    parent=bodies(string({bodies.Id})==string(body.ParentId));
                    r=body.InitialPosition(:)-parent.InitialPosition(:);
                    v=body.InitialVelocity(:)-parent.InitialVelocity(:);
                    h=cross(r,v); inclination="径向初态";
                    if norm(h)>1e-10*norm(r)*max(1,norm(v))
                        inclination=compose('%.2f°',acosd(max(-1,min(1,h(3)/norm(h)))));
                    end
                    mu=body.Mu+parent.Mu;
                    semimajor=1/(2/norm(r)-dot(v,v)/mu);
                    lines=[lines;"";"环绕天体  "+string(parent.Name); ...
                        "初始轨道倾角  "+inclination; ...
                        "初始半长轴  "+compose('%.1f km',semimajor/1000)];
                    if semimajor>0
                        lines=[lines;"初始轨道周期  "+compose('%.2f h',2*pi*sqrt(semimajor^3/mu)/3600)];
                    end
                end
                if string(body.Id)==string(obj.System.HomeBodyId)
                    lines=[lines;"";"我们的发射基地位于这里。"];
                end
                if obj.System.Id=="solar-system"
                    lines=[lines;"";"初始位置与速度 · NASA/JPL Horizons"; ...
                        "历元 JD "+compose('%.6f',obj.System.Epoch.JulianDate)+" TDB"; ...
                        "J2000 黄道坐标 · 牛顿多体传播"];
                end
            end
            obj.Details.Value=cellstr(lines);
        end
    end
end
