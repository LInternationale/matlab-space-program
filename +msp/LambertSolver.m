classdef LambertSolver
    %LAMBERTSOLVER Zero-revolution universal-variable two-point transfer.
    % The orbit normal selects the short/long branch's direction. Length and
    % time are scaled before solving; endpoint velocities retain SI units.
    % This is a seed for the numerical N-body corrector, not its force law.
    methods (Static)
        function [initialVelocity,finalVelocity]=solve(r1,r2,duration,mu,normal)
            if ~isnumeric(r1) || ~isnumeric(r2) || ~isreal(r1) || ~isreal(r2) || ...
                    numel(r1)~=3 || numel(r2)~=3 || any(~isfinite([r1(:);r2(:)])) || ...
                    ~isnumeric(duration) || ~isreal(duration) || ~isscalar(duration) || ...
                    ~isfinite(duration) || duration<=0 || ~isnumeric(mu) || ~isreal(mu) || ...
                    ~isscalar(mu) || ~isfinite(mu) || mu<=0
                error('msp:InvalidTransfer','Lambert inputs must be finite SI states with positive time and gravity.');
            end
            r1=double(r1(:)); r2=double(r2(:));
            if nargin<5, normal=cross(r1,r2); end
            if ~isnumeric(normal) || ~isreal(normal) || numel(normal)~=3 || ...
                    any(~isfinite(normal(:))) || norm(normal)==0
                error('msp:InvalidTransfer','A nonzero transfer-plane orientation is required.');
            end
            first=norm(r1); last=norm(r2);
            if min(first,last)<=0 || norm(cross(r1/first,r2/last))<1e-8
                error('msp:DegenerateTransfer','Collinear endpoints do not define a unique transfer plane.');
            end
            lengthScale=max(first,last); velocityScale=sqrt(mu/lengthScale);
            r1=r1/lengthScale; r2=r2/lengthScale; first=norm(r1); last=norm(r2);
            tau=duration*velocityScale/lengthScale;
            cosine=max(-1,min(1,dot(r1,r2)/(first*last)));
            direction=sign(dot(cross(r1,r2),normal(:)));
            if direction==0, direction=1; end
            parameter=direction*sqrt(first*last*(1+cosine));
            low=-4*pi^2; high=4*pi^2-1e-7;
            [lowTime,~]=msp.LambertSolver.time(low,first,last,parameter);
            while isfinite(lowTime) && lowTime>tau && low> -4096
                low=low*2;
                lowTime=msp.LambertSolver.time(low,first,last,parameter);
            end
            if isfinite(lowTime) && lowTime>tau
                error('msp:TransferUnavailable','Requested Lambert flight time lies outside the solver bracket.');
            end
            y=nan;
            for k=1:100
                z=(low+high)/2;
                [flightTime,y]=msp.LambertSolver.time(z,first,last,parameter);
                if ~isfinite(flightTime) || flightTime<tau
                    low=z;
                else
                    high=z;
                end
                if isfinite(flightTime) && abs(flightTime-tau)<2e-11*max(1,tau), break; end
            end
            if ~isfinite(flightTime) || ~isfinite(y) || y<=0 || ...
                    abs(flightTime-tau)>1e-7*max(1,tau)
                error('msp:TransferUnavailable','The Lambert time equation did not converge.');
            end
            f=1-y/first; g=parameter*sqrt(y); gdot=1-y/last;
            initialVelocity=velocityScale*(r2-f*r1)/g;
            finalVelocity=velocityScale*(gdot*r2-r1)/g;
        end
    end
    methods (Static,Access=private)
        function [duration,y]=time(z,r1,r2,parameter)
            [C,S]=msp.LambertSolver.stumpff(z);
            y=r1+r2+parameter*(z*S-1)/sqrt(C);
            duration=nan;
            if C<=0 || y<0 || ~isfinite(y), return; end
            duration=(y/C)^1.5*S+parameter*sqrt(y);
        end

        function [C,S]=stumpff(z)
            if abs(z)<1e-5
                C=.5-z/24+z*z/720-z^3/40320;
                S=1/6-z/120+z*z/5040-z^3/362880;
            elseif z>0
                root=sqrt(z); C=2*sin(root/2)^2/z; S=(root-sin(root))/root^3;
            else
                root=sqrt(-z); C=(cosh(root)-1)/(-z); S=(sinh(root)-root)/root^3;
            end
        end
    end
end
