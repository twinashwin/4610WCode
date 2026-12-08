// Pull still frames out of a video (macOS, no ffmpeg needed).
//   swiftc -O tools/video-frames.swift -o /tmp/video-frames
//   /tmp/video-frames videos/IMG_2963.MOV outdir 20.0 22.5 0.1 900
// = frames from 20.0 s to 22.5 s every 0.1 s, longest side 900 px, as outdir/fSSS.SS.jpg.
// Then: python3 tools/contact-sheet.py outdir sheet 6 3 300   (6 x 3 frames per sheet, 300 px wide each)

import AVFoundation
import AppKit
// usage: grab2 video outdir start end step maxdim
let a = CommandLine.arguments
let url = URL(fileURLWithPath: a[1]); let out = a[2]
let t0 = Double(a[3])!, t1 = Double(a[4])!, dt = Double(a[5])!, dim = Double(a[6])!
let asset = AVURLAsset(url: url)
let gen = AVAssetImageGenerator(asset: asset)
gen.appliesPreferredTrackTransform = true
gen.maximumSize = CGSize(width: dim, height: dim)
gen.requestedTimeToleranceBefore = CMTime(seconds: 0.02, preferredTimescale: 600)
gen.requestedTimeToleranceAfter = CMTime(seconds: 0.02, preferredTimescale: 600)
var t = t0
while t <= t1 + 1e-6 {
  if let img = try? gen.copyCGImage(at: CMTime(seconds: t, preferredTimescale: 600), actualTime: nil) {
    let rep = NSBitmapImageRep(cgImage: img)
    let data = rep.representation(using: .jpeg, properties: [.compressionFactor: 0.8])!
    try? data.write(to: URL(fileURLWithPath: "\(out)/f\(String(format: "%06.2f", t)).jpg"))
  }
  t += dt
}
