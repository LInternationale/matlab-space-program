classdef PayloadFairing
    %PAYLOADFAIRING Detachable shell; mass and aerodynamic state are shared.
    methods (Static)
        function fairing=definition()
            fairing=struct('Id',"lander-fairing",'Name',"着陆器整流罩", ...
                'Mass',80,'Height',6.4,'Radius',2.75,'DragCoefficient',.18,'MountStage',2);
        end

        function fairing=validate(fairing)
            template=msp.PayloadFairing.definition();
            if ~isstruct(fairing) || ~isscalar(fairing) || ~all(isfield(fairing,fieldnames(template)))
                error('msp:InvalidFairing','整流罩零件定义不完整。');
            end
            for name=["Id","Name"]
                value=fairing.(name);
                if ~((ischar(value) && isrow(value)) || (isstring(value) && isscalar(value))) || ...
                        strlength(string(value))==0
                    error('msp:InvalidFairing','整流罩名称无效。');
                end
                fairing.(name)=string(value);
            end
            for name=["Mass","Height","Radius","DragCoefficient","MountStage"]
                value=fairing.(name);
                if ~isnumeric(value) || ~isreal(value) || ~isscalar(value) || ~isfinite(value) || value<=0
                    error('msp:InvalidFairing','整流罩参数 %s 必须为有限正数。',name);
                end
            end
            if fairing.MountStage~=2, error('msp:InvalidFairing','当前整流罩安装于第二级。'); end
        end

        function value=attached(craft,state)
            value=isfield(craft,'Fairing') && state.stage<=2;
            if isfield(state,'fairingJettisoned'), value=value && ~state.fairingJettisoned; end
        end

        function value=mass(craft,state)
            value=0;
            if msp.PayloadFairing.attached(craft,state), value=craft.Fairing.Mass; end
        end

        function inertia=inertia(craft,state,geometry,totalMass)
            shellMass=msp.PayloadFairing.mass(craft,state);
            inertia=(totalMass-shellMass)*geometry.inertiaPerMass;
            if shellMass<=0, return; end
            f=craft.Fairing;
            % Thin cylindrical shell approximation plus the parallel-axis
            % offset from the retained stack's lumped centre of mass.
            centre=10+f.Height/2; baseCentre=6;
            if state.stage==2, baseCentre=10+geometry.bareLength/2; end
            offset=centre-baseCentre;
            inertia=inertia+shellMass*[f.Height^2/12+f.Radius^2/2+offset^2; ...
                f.Height^2/12+f.Radius^2/2+offset^2;f.Radius^2];
        end
    end
end
