classdef hw_ev3 < handle
    % USB and Bluetooth interface for LEGO EV3 motors and encoders.

    properties (Access = private)
        transport
        usbOpen = false
        p
        messageCounter = uint16(0)
        timeout = 3
    end

    methods
        function obj = hw_ev3(p, connection, varargin)
            if nargin < 2 || isempty(connection)
                connection = 'bt';
            end
            obj.validateParams(p);
            obj.p = p;
            if strcmpi(connection, 'usb')
                if ~isempty(varargin)
                    error('hw_ev3:InvalidUSBArguments', ...
                        'USB does not take a serial-device path.');
                end
                obj.openUSB();
                try
                    obj.stop();
                    types = obj.readMotorTypes();
                    ports = [obj.motorPortIndex(1), obj.motorPortIndex(2)] + 1;
                    if ~all(ismember(types(ports), [7 8]))
                        error('hw_ev3:MotorNotDetected', ...
                            ['Expected EV3 motors on ports %s and %s. The brick reports ' ...
                            'motor/device types A=%d, B=%d, C=%d, D=%d ' ...
                            '(7 = large motor, 8 = medium motor, 126 = disconnected).'], ...
                            obj.p.ports{:}, types(1), types(2), types(3), types(4));
                    end
                    obj.readTicks();
                catch ME
                    obj.closeTransport();
                    rethrow(ME);
                end
                return;
            end
            if ~any(strcmpi(char(connection), {'bt', 'bluetooth'}))
                error('hw_ev3:UnsupportedConnection', ...
                    'Use USB or Bluetooth for the EV3 connection.');
            end

            serialPath = obj.resolveSerialPath(varargin{:});

            if isempty(which('serialport'))
                error('hw_ev3:SerialportUnavailable', ...
                    ['MATLAB serialport is unavailable. The LEGO Mindstorms ' ...
                    'support package is not required, but serialport access ' ...
                    'requires Instrument Control Toolbox.']);
            end

            try
                obj.transport = serialport(serialPath, 115200);
                obj.transport.Timeout = obj.timeout;
            catch ME
                error('hw_ev3:ConnectionFailed', ...
                    'Could not open EV3 Bluetooth serial port "%s": %s', ...
                    serialPath, ME.message);
            end

            try
                obj.sendDirectCommand([ ...
                    uint8(hex2dec('B2')), uint8(0), obj.allPortsMask()], 0, false);
                obj.readTicks();
            catch ME
                obj.closeTransport();
                rethrow(ME);
            end
        end

        function ticks = readTicks(obj)
            portLeft = obj.motorPortIndex(1);
            portRight = obj.motorPortIndex(2);
            command = [ ...
                uint8(hex2dec('B3')), uint8(0), portLeft, uint8(hex2dec('60')), ...
                uint8(hex2dec('B3')), uint8(0), portRight, uint8(hex2dec('64'))];
            response = obj.sendDirectCommand(command, 8, true);
            data = response(6:13);

            ticks = [ ...
                double(typecast(uint8(data(1:4)), 'int32')); ...
                double(typecast(uint8(data(5:8)), 'int32'))];
        end

        function setPWM(obj, pwm)
            if ~isnumeric(pwm) || numel(pwm) ~= 2 || any(~isfinite(pwm(:)))
                error('hw_ev3:InvalidPWM', ...
                    'PWM must contain two finite numeric motor commands.');
            end

            pwm = round(min(max(double(pwm(:)), -obj.p.pwm_max), obj.p.pwm_max));
            pwm = pwm .* obj.p.motor_dir(:);

            command = uint8([]);
            for i = 1:2
                powerByte = typecast(int8(pwm(i)), 'uint8');
                command = [command, ...
                    uint8(hex2dec('A4')), uint8(0), obj.motorPortMask(i), ...
                    uint8(hex2dec('81')), powerByte]; %#ok<AGROW>
            end
            command = [command, uint8(hex2dec('A6')), uint8(0), obj.allPortsMask()];
            obj.sendDirectCommand(command, 0, false);
        end

        function stop(obj, brake)
            if nargin < 2
                brake = true;
            end
            command = [ ...
                uint8(hex2dec('A3')), uint8(0), obj.allPortsMask(), uint8(brake)];
            obj.sendDirectCommand(command, 0, false);
        end

        function delete(obj)
            if ~isempty(obj.transport) || obj.usbOpen
                try
                    obj.stop();
                catch ME
                    warning('hw_ev3:StopOnDeleteFailed', ...
                        'Could not stop EV3 motors during cleanup: %s', ME.message);
                end
                obj.closeTransport();
            end
        end
    end

    methods (Access = private)
        function types = readMotorTypes(obj)
            % GET_TYPEMODE returns two bytes per output port (type then mode).
            command = zeros(1, 24, 'uint8');
            for i = 0:3
                command(6*i + (1:6)) = uint8([hex2dec('99') 5 0 (16+i) ...
                    (hex2dec('60')+2*i) (hex2dec('61')+2*i)]);
            end
            response = obj.sendDirectCommand(command, 8, true);
            types = double(response(6:2:12));
        end

        function validateParams(~, p)
            required = {'ports', 'motor_dir', 'pwm_max'};
            for i = 1:numel(required)
                if ~isfield(p, required{i})
                    error('hw_ev3:InvalidParameters', ...
                        'Hardware parameters must include "%s".', required{i});
                end
            end
            if ~iscell(p.ports) || numel(p.ports) ~= 2 || ...
                    numel(p.motor_dir) ~= 2 || ~isnumeric(p.motor_dir) || ...
                    ~isreal(p.motor_dir) || any(~isfinite(p.motor_dir(:))) || ...
                    any(abs(p.motor_dir(:)) ~= 1) || ...
                    ~isscalar(p.pwm_max) || ~isnumeric(p.pwm_max) || ...
                    ~isreal(p.pwm_max) || ~isfinite(p.pwm_max) || ...
                    p.pwm_max <= 0 || p.pwm_max > 100
                error('hw_ev3:InvalidParameters', ...
                    'Expected two motor ports/directions and pwm_max in (0, 100].');
            end
        end

        function serialPath = resolveSerialPath(~, varargin)
            if numel(varargin) > 1
                error('hw_ev3:InvalidSerialPath', ...
                    'Provide at most one Bluetooth serial-device path.');
            end
            if ~isempty(varargin)
                serialPath = varargin{1};
                if isstring(serialPath) && isscalar(serialPath)
                    serialPath = char(serialPath);
                end
                if ~ischar(serialPath) || isempty(strtrim(serialPath))
                    error('hw_ev3:InvalidSerialPath', ...
                        'The Bluetooth serial-device path must be a non-empty string.');
                end
                serialPath = strtrim(serialPath);
                return;
            end

            candidates = [ ...
                dir('/dev/cu.EV3*'); ...
                dir('/dev/tty.EV3*')];
            if isempty(candidates)
                error('hw_ev3:BluetoothPortNotFound', ...
                    ['No /dev/cu.EV3* or /dev/tty.EV3* device was found. ' ...
                    'Pair the brick, or pass its device path as the third argument.']);
            end
            serialPath = fullfile('/dev', candidates(1).name);
        end

        function mask = motorPortMask(obj, index)
            port = upper(char(obj.p.ports{index}));
            switch port
                case 'A'
                    mask = uint8(1);
                case 'B'
                    mask = uint8(2);
                case 'C'
                    mask = uint8(4);
                case 'D'
                    mask = uint8(8);
                otherwise
                    error('hw_ev3:InvalidMotorPort', ...
                        'Unsupported EV3 motor port "%s". Use A, B, C, or D.', port);
            end
        end

        function index = motorPortIndex(obj, index)
            port = upper(char(obj.p.ports{index}));
            switch port
                case 'A'
                    index = uint8(0);
                case 'B'
                    index = uint8(1);
                case 'C'
                    index = uint8(2);
                case 'D'
                    index = uint8(3);
                otherwise
                    error('hw_ev3:InvalidMotorPort', ...
                        'Unsupported EV3 motor port "%s". Use A, B, C, or D.', port);
            end
        end

        function mask = allPortsMask(obj)
            mask = bitor(obj.motorPortMask(1), obj.motorPortMask(2));
        end

        function response = sendDirectCommand(obj, bytecodes, globalBytes, expectReply)
            if isempty(obj.transport) && ~obj.usbOpen
                error('hw_ev3:Disconnected', 'The EV3 connection is closed.');
            end

            obj.messageCounter = uint16(mod(double(obj.messageCounter) + 1, 65536));
            counter = obj.messageCounter;
            % Use acknowledged commands for USB, including motor writes.
            expectReply = expectReply || obj.usbOpen;
            if expectReply
                commandType = uint8(0);
            else
                commandType = uint8(128);
            end

            memorySize = uint16(globalBytes);
            bytecodes = uint8(bytecodes(:).');
            body = [commandType, ...
                uint8(bitand(memorySize, uint16(255))), ...
                uint8(bitshift(memorySize, -8)), bytecodes];
            messageSize = uint16(2 + numel(body));
            packet = [ ...
                uint8(bitand(messageSize, uint16(255))), ...
                uint8(bitshift(messageSize, -8)), ...
                uint8(bitand(counter, uint16(255))), ...
                uint8(bitshift(counter, -8)), body];

            response = [];
            if obj.usbOpen
                response = ev3_usb_hid('exchange', packet, obj.timeout);
            else
                write(obj.transport, packet, 'uint8');
                if expectReply
                    response = obj.readFrame();
                end
            end
            if expectReply
                responseCounter = uint16(response(3)) + ...
                    bitshift(uint16(response(4)), 8);
                if responseCounter ~= counter
                    error('hw_ev3:UnexpectedReply', ...
                        'EV3 reply counter mismatch (sent %d, received %d).', ...
                        counter, responseCounter);
                end
                if response(5) == uint8(4)
                    error('hw_ev3:CommandRejected', ...
                        'The EV3 brick rejected the direct command.');
                elseif response(5) ~= uint8(2)
                    error('hw_ev3:UnexpectedReply', ...
                        'Unexpected EV3 reply type 0x%02X.', response(5));
                end
                if numel(response) < 5 + globalBytes
                    error('hw_ev3:IncompleteReply', ...
                        'The EV3 reply did not contain the requested encoder data.');
                end
            end
        end

        function frame = readFrame(obj)
            lengthBytes = obj.readExact(2);
            messageSize = double(lengthBytes(1)) + ...
                256 * double(lengthBytes(2));
            if messageSize < 3 || messageSize > 1024
                error('hw_ev3:InvalidReply', ...
                    'Received invalid EV3 message size %d.', messageSize);
            end
            frame = [lengthBytes, obj.readExact(messageSize)];
        end

        function bytes = readExact(obj, count)
            timer = tic;
            while obj.transport.NumBytesAvailable < count
                if toc(timer) > obj.timeout
                    error('hw_ev3:ReadTimeout', ...
                        ['No EV3 reply received within %.1f seconds. Verify the ' ...
                        'paired Bluetooth serial path and that Bluetooth is enabled ' ...
                        'and visible on the brick.'], obj.timeout);
                end
                pause(0.005);
            end
            bytes = uint8(read(obj.transport, count, 'uint8'));
            bytes = bytes(:).';
        end

        function openUSB(obj)
            if ~ismac
                error('hw_ev3:UnsupportedUSBPlatform', ...
                    'The native EV3 USB bridge requires macOS.');
            end
            if exist('ev3_usb_hid', 'file') ~= 3
                sourceDir = fileparts(mfilename('fullpath'));
                libraryDir = fullfile(matlabroot, 'bin', computer('arch'));
                outputFile = fullfile(sourceDir, ['ev3_usb_hid.' mexext]);
                arguments = {'-I', fullfile(matlabroot, 'extern', 'include'), ...
                    '-L', libraryDir, ['-Wl,-rpath,' libraryDir], ...
                    '-o', outputFile, fullfile(sourceDir, 'ev3_usb_hid.c'), ...
                    fullfile(matlabroot, 'extern', 'version', 'c_mexapi_version.c')};
                % Quote every argument for the POSIX shell, including paths with apostrophes.
                quote = char(39);
                arguments = cellfun(@(arg) [quote strrep(arg, quote, ...
                    [quote char(34) quote char(34) quote]) quote], ...
                    arguments, 'UniformOutput', false);
                [status, output] = system(['/usr/bin/clang -bundle -lmex -lmx ' ...
                    '-framework IOKit -framework CoreFoundation ' strjoin(arguments, ' ')]);
                if status ~= 0
                    error('hw_ev3:USBBridgeBuildFailed', ...
                        ['Could not build the EV3 USB bridge. Install the Xcode ' ...
                        'Command Line Tools with xcode-select --install.\n%s'], output);
                end
                rehash;
            end
            ev3_usb_hid('open');
            obj.usbOpen = true;
        end

        function closeTransport(obj)
            if obj.usbOpen
                ev3_usb_hid('close');
                obj.usbOpen = false;
            end
            obj.transport = [];
        end
    end
end
