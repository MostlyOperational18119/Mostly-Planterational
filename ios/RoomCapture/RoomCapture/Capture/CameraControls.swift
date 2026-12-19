import ARKit
import AVFoundation
import Combine

/// Focus, exposure and white balance through the capture device ARKit itself uses
/// (`ARWorldTrackingConfiguration.configurableCaptureDeviceForPrimaryCamera`, iOS 16+).
/// For photogrammetry, locking all three after framing a typical part of the room keeps
/// images consistent; leaving them automatic copes better with bright windows.
final class CameraControls: ObservableObject {
    @Published private(set) var isAvailable = false
    @Published private(set) var focusLocked = false
    @Published private(set) var exposureLocked = false
    @Published private(set) var whiteBalanceLocked = false
    @Published private(set) var exposureBias: Float = 0
    @Published private(set) var biasRange: ClosedRange<Float> = -2...2
    @Published private(set) var lastError: String?

    private var device: AVCaptureDevice?

    /// Call after the AR session has started running.
    func attach() {
        device = ARWorldTrackingConfiguration.configurableCaptureDeviceForPrimaryCamera
        guard let d = device else { isAvailable = false; return }
        isAvailable = true
        biasRange = max(-3, d.minExposureTargetBias)...min(3, d.maxExposureTargetBias)
        exposureBias = d.exposureTargetBias
        focusLocked = d.focusMode == .locked
        exposureLocked = d.exposureMode == .locked
        whiteBalanceLocked = d.whiteBalanceMode == .locked
    }

    var supportsFocusLock: Bool { device?.isFocusModeSupported(.locked) ?? false }
    var supportsExposureLock: Bool { device?.isExposureModeSupported(.locked) ?? false }
    var supportsWhiteBalanceLock: Bool { device?.isWhiteBalanceModeSupported(.locked) ?? false }

    func setFocusLocked(_ locked: Bool) {
        configure { d in
            if locked, d.isFocusModeSupported(.locked) {
                d.focusMode = .locked
            } else if d.isFocusModeSupported(.continuousAutoFocus) {
                d.focusMode = .continuousAutoFocus
            }
        }
        focusLocked = device?.focusMode == .locked
    }

    func setExposureLocked(_ locked: Bool) {
        configure { d in
            if locked, d.isExposureModeSupported(.locked) {
                d.exposureMode = .locked
            } else if d.isExposureModeSupported(.continuousAutoExposure) {
                d.exposureMode = .continuousAutoExposure
            }
        }
        exposureLocked = device?.exposureMode == .locked
    }

    func setWhiteBalanceLocked(_ locked: Bool) {
        configure { d in
            if locked, d.isWhiteBalanceModeSupported(.locked) {
                d.whiteBalanceMode = .locked
            } else if d.isWhiteBalanceModeSupported(.continuousAutoWhiteBalance) {
                d.whiteBalanceMode = .continuousAutoWhiteBalance
            }
        }
        whiteBalanceLocked = device?.whiteBalanceMode == .locked
    }

    func setExposureBias(_ ev: Float) {
        let v = min(max(ev, biasRange.lowerBound), biasRange.upperBound)
        configure { d in d.setExposureTargetBias(v, completionHandler: nil) }
        exposureBias = v
    }

    /// Focus and meter at a point in capture-device coordinates ((0,0) top-left of the
    /// landscape sensor image, (1,1) bottom-right). Unlocks focus and exposure.
    func focusAndExpose(atDevicePoint p: CGPoint) {
        configure { d in
            if d.isFocusPointOfInterestSupported {
                d.focusPointOfInterest = p
                if d.isFocusModeSupported(.autoFocus) { d.focusMode = .autoFocus }
            }
            if d.isExposurePointOfInterestSupported {
                d.exposurePointOfInterest = p
                if d.isExposureModeSupported(.continuousAutoExposure) { d.exposureMode = .continuousAutoExposure }
            }
        }
        focusLocked = false
        exposureLocked = false
    }

    func lockAll(_ locked: Bool) {
        setFocusLocked(locked)
        setExposureLocked(locked)
        setWhiteBalanceLocked(locked)
    }

    private func configure(_ body: (AVCaptureDevice) -> Void) {
        guard let d = device else { return }
        do {
            try d.lockForConfiguration()
            body(d)
            d.unlockForConfiguration()
            lastError = nil
        } catch {
            lastError = error.localizedDescription
        }
    }
}
