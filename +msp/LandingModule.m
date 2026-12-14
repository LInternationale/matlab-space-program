classdef LandingModule
    %LANDINGMODULE A reusable propulsion-and-legs module for future assembly.
    % The current stack mounts it as stage 2, with the payload above it.
    % Module mass excludes that independently configured payload mass.
    methods (Static)
        function module=definition()
            module=struct('Id',"survey-lander",'Name',"巡游着陆器", ...
                'DryMass',320,'FuelCapacity',2400,'Thrust',32000,'Isp',345, ...
                'Height',4,'LegSpan',4.6,'MaxTouchdownSpeed',5, ...
                'MaxHorizontalSpeed',3,'MaxTiltDeg',20,'MountStage',2);
        end

        function craft=install(craft)
            if nargin<1 || isempty(craft)
                base=msp.Simulation(); craft=base.Craft;
                % This complete launch preset includes a matching booster.
                % Installing onto an explicit design preserves its booster.
                craft.Fuel1=7000; craft.Thrust1=170000; craft.Isp1=280;
            end
            if ~isstruct(craft) || ~isscalar(craft)
                error('msp:InvalidLander','着陆器需要一个航天器配置。');
            end
            module=msp.LandingModule.definition();
            craft.Lander=module;
            craft.Fairing=msp.PayloadFairing.definition();
            craft.Dry2=module.DryMass; craft.Fuel2=module.FuelCapacity;
            craft.Thrust2=module.Thrust; craft.Isp2=module.Isp;
            craft.WheelTorque=max(100,craft.WheelTorque);
            craft.RCSTorque=max(900,craft.RCSTorque); craft.RCSFuel=max(24,craft.RCSFuel);
        end

        function module=validate(module)
            reference=msp.LandingModule.definition();
            if ~isstruct(module) || ~isscalar(module) || ~all(isfield(module,fieldnames(reference)))
                error('msp:InvalidLander','着陆器零件定义不完整。');
            end
            for name=["Id","Name"]
                value=module.(name);
                if ~(ischar(value) && isrow(value)) && ~(isstring(value) && isscalar(value))
                    error('msp:InvalidLander','着陆器名称无效。');
                end
                if strlength(string(value))==0, error('msp:InvalidLander','着陆器名称不能为空。'); end
                module.(name)=string(value);
            end
            for name=["DryMass","FuelCapacity","Thrust","Isp","Height","LegSpan", ...
                    "MaxTouchdownSpeed","MaxHorizontalSpeed","MaxTiltDeg","MountStage"]
                value=module.(name);
                if ~isnumeric(value) || ~isreal(value) || ~isscalar(value) || ~isfinite(value) || value<=0
                    error('msp:InvalidLander','着陆器参数 %s 必须为有限正数。',name);
                end
            end
            if module.MaxTiltDeg>=90 || module.MountStage~=2
                error('msp:InvalidLander','当前着陆器必须安装于第二级，接地倾角小于 90 度。');
            end
        end
    end
end
