function wait_msp_map(app)
%WAIT_MSP_MAP Wait for the current asynchronous map forecast and its graphics.
% Test callers use this only before reading or clicking forecast geometry.
clock=tic; status=[];
while toc(clock)<30
    app.Session.refresh(); drawnow limitrate;
    status=app.Session.mapForecastStatus();
    if status.Ready
        app.Session.refresh(); drawnow limitrate;
        status=app.Session.mapForecastStatus();
        if status.Ready, return; end
    end
    pause(.03);
end
error('msp:ValidationMapForecastTimeout', ...
    'The map forecast did not become ready within 30 s: %s',jsonencode(status));
end
