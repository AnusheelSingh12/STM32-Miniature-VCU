
function VCU_Dashboard
% LIVE VCU HARDWARE DASHBOARD
% STM32 NUCLEO-F446RE telemetry over USB serial.
%
% Expected firmware fields:
% time_ms,apps1_raw,apps1_pct,apps2_raw,apps2_pct,brake_raw,
% brake_pct,apps_fault,brake_override,encoder_count,
% measured_rpm,target_rpm,pwm,motor_state

clc;

%% SERIAL CONFIGURATION

portName = "COM11";       % Change to the Nucleo's actual COM port
baudRate = 115200;
samplePeriod = 0.10;
maxPoints = 300;

%% GLOBAL DASHBOARD VARIABLES

mcu = [];
pollTimer = [];
isClosing = false;
timeOriginMs = NaN;

timeHistory = [];
targetHistory = [];
motorHistory = [];
apps1History = [];
apps2History = [];
brakeHistory = [];
pwmHistory = [];

logFile = -1;

%% REMOVE OLD DASHBOARD

oldFig = findall(groot,'Type','figure','Tag','LIVE_VCU_DATA');

if ~isempty(oldFig)
    delete(oldFig);
end

%% MAIN FIGURE

fig = uifigure( ...
    'Name','Live VCU Hardware Data', ...
    'Position',[40 40 1320 820], ...
    'Color',[0.045 0.060 0.080], ...
    'Tag','LIVE_VCU_DATA', ...
    'Resize','on', ...
    'CloseRequestFcn',@closeDashboard);

%% HEADER

uilabel(fig, ...
    'Text','LIVE VCU DATA', ...
    'Position',[30 755 650 38], ...
    'FontSize',26, ...
    'FontWeight','bold', ...
    'FontColor',[0.91 0.96 1.00]);

uilabel(fig, ...
    'Text','NUCLEO-F446RE  |  HARDWARE TELEMETRY', ...
    'Position',[33 732 650 20], ...
    'FontSize',10, ...
    'FontColor',[0.48 0.69 0.82]);

uilabel(fig, ...
    'Text','HARDWARE MODE', ...
    'Position',[1020 755 260 28], ...
    'FontSize',14, ...
    'FontWeight','bold', ...
    'FontColor',[0.30 0.90 0.60]);

connectionLabel = uilabel(fig, ...
    'Text','DISCONNECTED', ...
    'Position',[1020 728 260 22], ...
    'FontSize',11, ...
    'FontWeight','bold', ...
    'FontColor',[1.00 0.43 0.40]);

%% TELEMETRY CARDS

xPos = [30 465 900];
yPos = [635 555 475];

cardNames = { ...
    'APPS-1 POSITION', ...
    'APPS-2 POSITION', ...
    'BRAKE INPUT', ...
    'TARGET MOTOR SPEED', ...
    'MEASURED MOTOR SPEED', ...
    'MOTOR PWM OUTPUT', ...
    'ENCODER COUNT', ...
    'MOTOR STATE'};

cardUnits = {'%','%','%','RPM','RPM','/ 255','counts',''};

cardLabels = cell(1,8);

for k = 1:8

    col = mod(k-1,3)+1;
    row = floor((k-1)/3)+1;

    uipanel(fig, ...
        'Position',[xPos(col) yPos(row) 400 66], ...
        'BackgroundColor',[0.095 0.125 0.160], ...
        'BorderType','line');

    uilabel(fig, ...
        'Text',cardNames{k}, ...
        'Position',[xPos(col)+12 yPos(row)+39 375 18], ...
        'FontSize',10, ...
        'FontWeight','bold', ...
        'FontColor',[0.57 0.75 0.87]);

    cardLabels{k} = uilabel(fig, ...
        'Text',['-- ' cardUnits{k}], ...
        'Position',[xPos(col)+12 yPos(row)+5 375 32], ...
        'FontSize',21, ...
        'FontWeight','bold', ...
        'FontColor',[0.92 0.97 1.00]);

end

%% SYSTEM STATUS PANEL

statusPanel = uipanel(fig, ...
    'Title','SYSTEM STATUS', ...
    'Position',[30 425 1260 38], ...
    'BackgroundColor',[0.075 0.095 0.125], ...
    'ForegroundColor',[0.85 0.91 0.97], ...
    'FontWeight','bold');

appsStatus = uilabel(statusPanel, ...
    'Text','APPS: WAITING', ...
    'Position',[12 3 330 20], ...
    'FontSize',10, ...
    'FontWeight','bold', ...
    'FontColor',[0.70 0.75 0.80]);

brakeStatus = uilabel(statusPanel, ...
    'Text','BRAKE OVERRIDE: WAITING', ...
    'Position',[420 3 340 20], ...
    'FontSize',10, ...
    'FontWeight','bold', ...
    'FontColor',[0.70 0.75 0.80]);

serialStatus = uilabel(statusPanel, ...
    'Text','SERIAL: NOT CONNECTED', ...
    'Position',[840 3 390 20], ...
    'FontSize',10, ...
    'FontWeight','bold', ...
    'FontColor',[1.00 0.50 0.42]);

%% GRAPH 1: MOTOR SPEED RESPONSE

axRPM = makeAxes( ...
    [30 160 400 245], ...
    'MOTOR SPEED RESPONSE', ...
    'Time (s)', ...
    'RPM');

targetLine = animatedline(axRPM, ...
    'Color',[0.15 0.77 1.00], ...
    'LineWidth',1.8, ...
    'DisplayName','Target RPM');

motorLine = animatedline(axRPM, ...
    'Color',[1.00 0.63 0.22], ...
    'LineWidth',1.8, ...
    'DisplayName','Measured RPM');

legend(axRPM, ...
    'Location','northwest', ...
    'TextColor',[0.90 0.95 1.00], ...
    'Color',[0.10 0.14 0.19]);

%% GRAPH 2: APPS TRACKING

axAPPS = makeAxes( ...
    [460 160 400 245], ...
    'ACCELERATOR SENSOR TRACKING', ...
    'Time (s)', ...
    'Position (%)');

apps1Line = animatedline(axAPPS, ...
    'Color',[0.15 0.77 1.00], ...
    'LineWidth',1.8, ...
    'DisplayName','APPS-1');

apps2Line = animatedline(axAPPS, ...
    'Color',[0.55 0.95 0.55], ...
    'LineWidth',1.8, ...
    'DisplayName','APPS-2');

axAPPS.YLim = [0 100];

legend(axAPPS, ...
    'Location','northwest', ...
    'TextColor',[0.90 0.95 1.00], ...
    'Color',[0.10 0.14 0.19]);

%% GRAPH 3: BRAKE INPUT VS PWM

axControl = makeAxes( ...
    [890 160 400 245], ...
    'BRAKE INPUT VS MOTOR PWM', ...
    'Time (s)', ...
    'Percentage (%)');

brakeLine = animatedline(axControl, ...
    'Color',[1.00 0.45 0.40], ...
    'LineWidth',1.8, ...
    'DisplayName','Brake Input');

pwmLine = animatedline(axControl, ...
    'Color',[0.75 0.60 1.00], ...
    'LineWidth',1.8, ...
    'DisplayName','PWM Output (%)');

axControl.YLim = [0 100];

legend(axControl, ...
    'Location','northwest', ...
    'TextColor',[0.90 0.95 1.00], ...
    'Color',[0.10 0.14 0.19]);

%% CONTROL BUTTONS

uibutton(fig,'push', ...
    'Text','CONNECT / START', ...
    'Position',[30 100 175 40], ...
    'FontWeight','bold', ...
    'BackgroundColor',[0.08 0.43 0.33], ...
    'FontColor',[1 1 1], ...
    'ButtonPushedFcn',@connectSerial);

uibutton(fig,'push', ...
    'Text','STOP / DISCONNECT', ...
    'Position',[215 100 175 40], ...
    'FontWeight','bold', ...
    'BackgroundColor',[0.48 0.18 0.18], ...
    'FontColor',[1 1 1], ...
    'ButtonPushedFcn',@stopSerial);

uibutton(fig,'push', ...
    'Text','CLEAR PLOTS', ...
    'Position',[400 100 135 40], ...
    'BackgroundColor',[0.18 0.25 0.34], ...
    'FontColor',[1 1 1], ...
    'ButtonPushedFcn',@clearPlots);

logButton = uibutton(fig,'push', ...
    'Text','START CSV LOG', ...
    'Position',[545 100 155 40], ...
    'FontWeight','bold', ...
    'BackgroundColor',[0.18 0.30 0.43], ...
    'FontColor',[1 1 1], ...
    'ButtonPushedFcn',@toggleLogging);

uibutton(fig,'push', ...
    'Text','CLOSE DASHBOARD', ...
    'Position',[710 100 175 40], ...
    'FontWeight','bold', ...
    'BackgroundColor',[0.30 0.20 0.22], ...
    'FontColor',[1 1 1], ...
    'ButtonPushedFcn',@closeDashboard);

uilabel(fig, ...
    'Text','STM32 USB SERIAL  |  115200 BAUD', ...
    'Position',[900 105 390 25], ...
    'FontSize',10, ...
    'FontColor',[0.60 0.75 0.85]);

uilabel(fig, ...
    'Text',['Live hardware measurements only. Voltage/current/power ' ...
    'are omitted until those sensors are integrated.'], ...
    'Position',[30 35 1260 30], ...
    'FontSize',10, ...
    'FontColor',[0.66 0.73 0.80]);

%% NESTED FUNCTION: CREATE AXES

    function ax = makeAxes(position,titleText,xText,yText)

        ax = uiaxes(fig, ...
            'Position',position, ...
            'Color',[0.065 0.085 0.115], ...
            'XColor',[0.75 0.83 0.90], ...
            'YColor',[0.75 0.83 0.90]);

        ax.GridColor = [0.30 0.39 0.48];
        ax.GridAlpha = 0.35;

        ax.XGrid = 'on';
        ax.YGrid = 'on';

        title(ax,titleText, ...
            'Color',[0.90 0.95 1.00], ...
            'FontSize',11);

        xlabel(ax,xText);
        ylabel(ax,yText);

        hold(ax,'on');

    end

%% NESTED FUNCTION: CONNECT SERIAL

    function connectSerial(~,~)

        if isClosing
            return;
        end

        if ~isempty(mcu)

            connectionLabel.Text = 'ALREADY CONNECTED';
            return;

        end

        connectionLabel.Text = 'CONNECTING...';
        serialStatus.Text = 'SERIAL: CONNECTING';

        drawnow;

        try

            ports = serialportlist("available");

            if ~any(strcmpi(string(ports),portName))

                connectionLabel.Text = portName + " NOT AVAILABLE";
                serialStatus.Text = 'SERIAL: PORT NOT FOUND';

                return;

            end

            mcu = serialport(portName,baudRate);

            configureTerminator(mcu,"LF");

            mcu.Timeout = 1;

            flush(mcu);

            timeOriginMs = NaN;

            connectionLabel.Text = 'WAITING FOR TELEMETRY...';

            pollTimer = timer( ...
                'ExecutionMode','fixedSpacing', ...
                'Period',samplePeriod, ...
                'BusyMode','drop', ...
                'TimerFcn',@readTelemetry);

            start(pollTimer);

        catch ME

            stopSerial();

            if ~isClosing && isvalid(fig)

                connectionLabel.Text = 'CONNECTION ERROR';
                serialStatus.Text = 'SERIAL: ERROR';

                uialert(fig,ME.message,'Serial Connection Error');

            end

        end

    end

%% NESTED FUNCTION: READ TELEMETRY

    function readTelemetry(~,~)

        if isClosing || isempty(mcu) || ~isvalid(fig)
            return;
        end

        try

            rowsRead = 0;

            while mcu.NumBytesAvailable > 0 && rowsRead < 20

                row = strtrim(readline(mcu));

                rowsRead = rowsRead + 1;

                if strlength(row) == 0 || startsWith(row,"time_ms")
                    continue;
                end

                fields = split(row,",");

                % 13 numeric columns followed by motor-state text.

                if numel(fields) ~= 14
                    continue;
                end

                v = str2double(fields(1:13));

                motorStateText = strtrim(fields(14));

                if any(~isfinite(v)) || strlength(motorStateText) == 0
                    continue;
                end

                % Validate fault flags.

                if ~ismember(v(8),[0 1]) || ~ismember(v(9),[0 1])
                    continue;
                end

                % Validate percentages.

                if any(v([3 5 7]) < 0 | v([3 5 7]) > 100)
                    continue;
                end

                % Validate raw ADC and PWM values.

                if any(v([2 4 6 13]) < 0) || v(13) > 255
                    continue;
                end

                %% RELATIVE TIME

                if isnan(timeOriginMs)
                    timeOriginMs = v(1);
                end

                t = (v(1)-timeOriginMs)/1000;

                %% UPDATE HISTORY

                timeHistory(end+1) = t;
                targetHistory(end+1) = v(12);
                motorHistory(end+1) = v(11);

                apps1History(end+1) = v(3);
                apps2History(end+1) = v(5);

                brakeHistory(end+1) = v(7);

                pwmHistory(end+1) = (v(13)/255)*100;

                %% LIMIT GRAPH HISTORY

                if numel(timeHistory) > maxPoints

                    timeHistory(1) = [];
                    targetHistory(1) = [];
                    motorHistory(1) = [];

                    apps1History(1) = [];
                    apps2History(1) = [];

                    brakeHistory(1) = [];
                    pwmHistory(1) = [];

                end

                %% UPDATE TELEMETRY CARDS

                values = { ...
                    sprintf('%.1f %%',v(3)), ...
                    sprintf('%.1f %%',v(5)), ...
                    sprintf('%.1f %%',v(7)), ...
                    sprintf('%.1f RPM',v(12)), ...
                    sprintf('%.1f RPM',v(11)), ...
                    sprintf('%d / 255',round(v(13))), ...
                    sprintf('%d',round(v(10))), ...
                    char(motorStateText)};

                for j = 1:8
                    cardLabels{j}.Text = values{j};
                end

                %% APPS STATUS

                if v(8) == 1

                    appsStatus.Text = 'APPS: PLAUSIBILITY FAULT';
                    appsStatus.FontColor = [1.00 0.30 0.28];

                else

                    appsStatus.Text = 'APPS: NORMAL';
                    appsStatus.FontColor = [0.30 0.90 0.55];

                end

                %% BRAKE STATUS

                if v(9) == 1

                    brakeStatus.Text = 'BRAKE OVERRIDE: ACTIVE';
                    brakeStatus.FontColor = [1.00 0.35 0.30];

                else

                    brakeStatus.Text = 'BRAKE OVERRIDE: INACTIVE';
                    brakeStatus.FontColor = [0.30 0.90 0.55];

                end

                %% CONNECTION STATUS

                connectionLabel.Text = 'CONNECTED | LIVE DATA';
                connectionLabel.FontColor = [0.25 0.90 0.60];

                serialStatus.Text = 'SERIAL: RECEIVING TELEMETRY';
                serialStatus.FontColor = [0.25 0.90 0.60];

                %% UPDATE LIVE GRAPHS

                clearpoints(targetLine);
                clearpoints(motorLine);

                clearpoints(apps1Line);
                clearpoints(apps2Line);

                clearpoints(brakeLine);
                clearpoints(pwmLine);

                addpoints(targetLine,timeHistory,targetHistory);
                addpoints(motorLine,timeHistory,motorHistory);

                addpoints(apps1Line,timeHistory,apps1History);
                addpoints(apps2Line,timeHistory,apps2History);

                addpoints(brakeLine,timeHistory,brakeHistory);
                addpoints(pwmLine,timeHistory,pwmHistory);

                %% UPDATE X AXIS

                if numel(timeHistory) > 1

                    left = timeHistory(1);
                    right = max(timeHistory(end),left+1);

                    axRPM.XLim = [left right];
                    axAPPS.XLim = [left right];
                    axControl.XLim = [left right];

                end

                %% CSV LOGGING

                if logFile >= 0

                    fprintf(logFile, ...
                        ['%.0f,%.0f,%.2f,%.0f,%.2f,' ...
                        '%.0f,%.2f,%d,%d,%.0f,%.3f,%.3f,%.0f,%s\n'], ...
                        v(1),v(2),v(3),v(4),v(5), ...
                        v(6),v(7),round(v(8)),round(v(9)), ...
                        v(10),v(11),v(12),v(13), ...
                        char(motorStateText));

                end

            end

            drawnow limitrate;

        catch ME

            if ~isClosing && isvalid(fig)

                connectionLabel.Text = 'TELEMETRY READ ERROR';
                connectionLabel.FontColor = [1.00 0.35 0.30];

                serialStatus.Text = 'SERIAL: READ ERROR';

                disp("Live VCU Data read error: " + ME.message);

            end

        end

    end

%% NESTED FUNCTION: STOP SERIAL

    function stopSerial(varargin)

        % Stop and delete timer.

        if ~isempty(pollTimer)

            try

                if isvalid(pollTimer)

                    stop(pollTimer);
                    delete(pollTimer);

                end

            catch ME

                disp("Timer cleanup: " + ME.message);

            end

        end

        pollTimer = [];

        % Close serial connection.

        if ~isempty(mcu)

            try

                delete(mcu);

            catch ME

                disp("Serial cleanup: " + ME.message);

            end

        end

        mcu = [];

        % Close active CSV log.

        if logFile >= 0

            fclose(logFile);
            logFile = -1;

            if isvalid(logButton)
                logButton.Text = 'START CSV LOG';
            end

        end

        % Update interface.

        if ~isClosing && isvalid(fig)

            connectionLabel.Text = 'DISCONNECTED';
            connectionLabel.FontColor = [1.00 0.45 0.40];

            serialStatus.Text = 'SERIAL: NOT CONNECTED';
            serialStatus.FontColor = [1.00 0.50 0.42];

        end

    end

%% NESTED FUNCTION: CLEAR PLOTS

    function clearPlots(~,~)

        timeHistory = [];
        targetHistory = [];
        motorHistory = [];

        apps1History = [];
        apps2History = [];

        brakeHistory = [];
        pwmHistory = [];

        timeOriginMs = NaN;

        clearpoints(targetLine);
        clearpoints(motorLine);

        clearpoints(apps1Line);
        clearpoints(apps2Line);

        clearpoints(brakeLine);
        clearpoints(pwmLine);

    end

%% NESTED FUNCTION: CSV LOGGING

    function toggleLogging(~,~)

        if logFile >= 0

            fclose(logFile);
            logFile = -1;

            logButton.Text = 'START CSV LOG';

            return;

        end

        [fileName,pathName] = uiputfile( ...
            'VCU_Hardware_Telemetry.csv', ...
            'Save VCU Hardware Telemetry');

        if isequal(fileName,0)
            return;
        end

        logFile = fopen(fullfile(pathName,fileName),'w');

        if logFile < 0

            uialert(fig, ...
                'Could not create the CSV file.', ...
                'Logging Error');

            return;

        end

        fprintf(logFile,[ ...
            'time_ms,apps1_raw,apps1_pct,apps2_raw,apps2_pct,' ...
            'brake_raw,brake_pct,apps_fault,brake_override,' ...
            'encoder_count,measured_rpm,target_rpm,pwm,motor_state\n']);

        logButton.Text = 'STOP CSV LOG';

    end

%% NESTED FUNCTION: CLOSE DASHBOARD

    function closeDashboard(~,~)

        if isClosing
            return;
        end

        isClosing = true;

        stopSerial();

        if isvalid(fig)
            delete(fig);
        end

    end

end