/** Offline/mock camera feeds for frontend-only development (VITE_OFFLINE=true). */

export const OFFLINE_MODE = import.meta.env.VITE_OFFLINE === "true";

/** Stable camera ids matching production naming (ip_*, usb_*). */
export const MOCK_CAMERA_NAMES = [
  "ip_1",
  "ip_2",
  "usb_0",
  "usb_2",
  "usb_4",
  "usb_6",
];

export const MOCK_USB_DEVICE_PATHS = {
  usb_0: "/dev/video0",
  usb_2: "/dev/video2",
  usb_4: "/dev/video4",
  usb_6: "/dev/video6",
};

export function mockCameraImageUrl(cameraName) {
  return `/mock-cameras/${encodeURIComponent(cameraName)}.svg`;
}

export function mockCamerasResponse() {
  return {
    cameras: [...MOCK_CAMERA_NAMES],
    usb_device_paths: { ...MOCK_USB_DEVICE_PATHS },
  };
}
