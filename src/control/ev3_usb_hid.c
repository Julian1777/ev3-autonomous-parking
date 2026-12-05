#include "mex.h"
#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/hid/IOHIDLib.h>
#include <stdint.h>
#include <string.h>

#define REPORT_CAPACITY 1024

static IOHIDDeviceRef device;
static CFRunLoopRef run_loop;
static CFStringRef run_loop_mode;
static uint8_t input_report[REPORT_CAPACITY];
static uint8_t reply[REPORT_CAPACITY];
static size_t reply_size;
static uint8_t expected_counter[2];

static void close_device(void)
{
    if (device == NULL)
        return;

    IOHIDDeviceUnscheduleFromRunLoop(device, run_loop, run_loop_mode);
    IOHIDDeviceClose(device, kIOHIDOptionsTypeNone);
    CFRelease(device);
    CFRelease(run_loop);
    CFRelease(run_loop_mode);
    device = NULL;
}

static void receive_report(void *context, IOReturn result, void *sender,
                           IOHIDReportType type, uint32_t report_id,
                           uint8_t *report, CFIndex length)
{
    if (result != kIOReturnSuccess || length < 5 ||
        memcmp(report + 2, expected_counter, 2) != 0)
        return;

    size_t frame_size = 2 + report[0] + 256 * report[1];
    if (frame_size >= 5 && frame_size <= (size_t)length &&
        frame_size <= sizeof(reply)) {
        memcpy(reply, report, frame_size);
        reply_size = frame_size;
        CFRunLoopStop(run_loop);
    }
}

static void open_device(void)
{
    if (device != NULL)
        mexErrMsgIdAndTxt("ev3_usb_hid:AlreadyOpen", "An EV3 USB connection is already open.");

    IOHIDManagerRef manager = IOHIDManagerCreate(kCFAllocatorDefault, kIOHIDOptionsTypeNone);
    int vendor = 0x0694;
    int product = 0x0005;
    CFNumberRef vendor_id = CFNumberCreate(NULL, kCFNumberIntType, &vendor);
    CFNumberRef product_id = CFNumberCreate(NULL, kCFNumberIntType, &product);
    const void *keys[] = {CFSTR(kIOHIDVendorIDKey), CFSTR(kIOHIDProductIDKey),
                          CFSTR(kIOHIDTransportKey)};
    const void *values[] = {vendor_id, product_id, CFSTR("USB")};
    CFDictionaryRef matching = CFDictionaryCreate(NULL, keys, values, 3,
        &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);

    IOHIDManagerSetDeviceMatching(manager, matching);
    CFSetRef devices = IOHIDManagerCopyDevices(manager);
    CFIndex count = devices == NULL ? 0 : CFSetGetCount(devices);
    if (count == 1) {
        const void *match;
        CFSetGetValues(devices, &match);
        device = (IOHIDDeviceRef)CFRetain(match);
    }
    if (devices != NULL)
        CFRelease(devices);
    CFRelease(matching);
    CFRelease(product_id);
    CFRelease(vendor_id);
    CFRelease(manager);

    if (count != 1)
        mexErrMsgIdAndTxt("ev3_usb_hid:DeviceCount",
                         "Expected one powered EV3 brick on USB. Found %ld.", (long)count);

    IOReturn status = IOHIDDeviceOpen(device, kIOHIDOptionsTypeNone);
    if (status != kIOReturnSuccess) {
        CFRelease(device);
        device = NULL;
        mexErrMsgIdAndTxt("ev3_usb_hid:OpenFailed", "Could not open EV3 USB HID (0x%08x).",
                         (unsigned int)status);
    }

    run_loop = (CFRunLoopRef)CFRetain(CFRunLoopGetCurrent());
    // The run loop can retain its mode after MATLAB unloads this MEX module.
    run_loop_mode = CFStringCreateWithCString(NULL, "EV3USBHID", kCFStringEncodingASCII);
    IOHIDDeviceRegisterInputReportCallback(device, input_report, sizeof(input_report),
                                           receive_report, NULL);
    IOHIDDeviceScheduleWithRunLoop(device, run_loop, run_loop_mode);
    mexAtExit(close_device);
}

void mexFunction(int nlhs, mxArray *plhs[], int nrhs, const mxArray *prhs[])
{
    char operation[12];
    if (nrhs < 1 || !mxIsChar(prhs[0]) ||
        mxGetString(prhs[0], operation, sizeof(operation)) != 0)
        mexErrMsgIdAndTxt("ev3_usb_hid:Arguments", "Supply a bridge operation.");

    if (nrhs == 1 && nlhs == 0 && strcmp(operation, "open") == 0) {
        open_device();
        return;
    }
    if (nrhs == 1 && nlhs == 0 && strcmp(operation, "close") == 0) {
        close_device();
        return;
    }
    if (nrhs != 3 || nlhs != 1 || strcmp(operation, "exchange") != 0 ||
        !mxIsUint8(prhs[1]) || mxIsSparse(prhs[1]) ||
        mxGetNumberOfElements(prhs[1]) < 7 ||
        mxGetNumberOfElements(prhs[1]) > REPORT_CAPACITY ||
        !mxIsDouble(prhs[2]) || mxGetNumberOfElements(prhs[2]) != 1 ||
        !mxIsFinite(mxGetScalar(prhs[2])) || mxGetScalar(prhs[2]) <= 0)
        mexErrMsgIdAndTxt("ev3_usb_hid:Arguments", "Supply a USB packet and a positive timeout.");
    if (device == NULL)
        mexErrMsgIdAndTxt("ev3_usb_hid:Disconnected", "The EV3 USB connection is closed.");

    const uint8_t *packet = mxGetData(prhs[1]);
    size_t packet_size = mxGetNumberOfElements(prhs[1]);
    memcpy(expected_counter, packet + 2, sizeof(expected_counter));
    reply_size = 0;
    IOReturn status = IOHIDDeviceSetReport(device, kIOHIDReportTypeOutput, 0,
                                         packet, packet_size);
    if (status != kIOReturnSuccess)
        mexErrMsgIdAndTxt("ev3_usb_hid:WriteFailed", "Could not write EV3 USB report (0x%08x).",
                         (unsigned int)status);

    CFRunLoopRunInMode(run_loop_mode, mxGetScalar(prhs[2]), false);
    if (reply_size == 0)
        mexErrMsgIdAndTxt("ev3_usb_hid:Timeout", "Timed out waiting for an EV3 USB reply.");

    plhs[0] = mxCreateNumericMatrix(1, reply_size, mxUINT8_CLASS, mxREAL);
    memcpy(mxGetData(plhs[0]), reply, reply_size);
}
