package ca.mcmaster.sorting.vision

import android.content.Context
import android.graphics.Bitmap
import android.graphics.Matrix
import android.util.Size
import androidx.camera.core.Camera
import androidx.camera.core.CameraSelector
import androidx.camera.core.CameraState
import androidx.camera.core.ImageCapture
import androidx.camera.core.ImageCaptureException
import androidx.camera.core.ImageProxy
import androidx.camera.core.Preview
import androidx.camera.core.resolutionselector.AspectRatioStrategy
import androidx.camera.core.resolutionselector.ResolutionSelector
import androidx.camera.core.resolutionselector.ResolutionStrategy
import androidx.camera.lifecycle.ProcessCameraProvider
import androidx.core.content.ContextCompat
import androidx.lifecycle.LifecycleOwner
import com.google.android.gms.tasks.Tasks
import com.google.mlkit.vision.barcode.BarcodeScannerOptions
import com.google.mlkit.vision.barcode.BarcodeScanning
import com.google.mlkit.vision.barcode.common.Barcode
import com.google.mlkit.vision.common.InputImage
import com.google.mlkit.vision.text.Text
import com.google.mlkit.vision.text.TextRecognition
import com.google.mlkit.vision.text.latin.TextRecognizerOptions
import java.util.concurrent.CompletableFuture
import java.util.concurrent.Executors
import java.util.concurrent.TimeUnit
import java.util.concurrent.TimeoutException
import java.util.concurrent.locks.ReentrantLock

/**
 * Owns the back camera (bound to [lifecycleOwner], normally the foreground
 * service) and runs capture -> ML Kit OCR + barcode scan -> [LabelParser].
 */
class LabelReader(private val context: Context, private val lifecycleOwner: LifecycleOwner) {

    private val cameraExecutor = Executors.newSingleThreadExecutor()
    private val textRecognizer = TextRecognition.getClient(TextRecognizerOptions.DEFAULT_OPTIONS)
    private val barcodeScanner = BarcodeScanning.getClient(
        BarcodeScannerOptions.Builder()
            .setBarcodeFormats(
                Barcode.FORMAT_CODE_128, Barcode.FORMAT_CODE_39, Barcode.FORMAT_CODE_93,
                Barcode.FORMAT_CODABAR, Barcode.FORMAT_ITF, Barcode.FORMAT_EAN_13,
                Barcode.FORMAT_EAN_8, Barcode.FORMAT_UPC_A, Barcode.FORMAT_UPC_E,
            )
            .build()
    )

    /** One read at a time; a second request waits for the first. */
    private val readLock = ReentrantLock()

    @Volatile private var imageCapture: ImageCapture? = null
    private var provider: ProcessCameraProvider? = null
    private var camera: Camera? = null
    private var torch = false
    private var zoom = 1f

    // Live view: bound only while the activity shows it (see setPreviewSurface).
    private var preview: Preview? = null
    private var previewSurface: Preview.SurfaceProvider? = null

    /** 4:3, the same field of view as the captured frame. */
    private val resolution = ResolutionSelector.Builder()
        .setAspectRatioStrategy(AspectRatioStrategy.RATIO_4_3_FALLBACK_AUTO_STRATEGY)
        .setResolutionStrategy(
            ResolutionStrategy(Size(1920, 1440), ResolutionStrategy.FALLBACK_RULE_CLOSEST_LOWER_THEN_HIGHER)
        )
        .build()

    /** Binds the camera. Call on the main thread. */
    fun start(torch: Boolean) {
        this.torch = torch
        val future = ProcessCameraProvider.getInstance(context)
        future.addListener({
            try {
                val p = future.get()
                val capture = ImageCapture.Builder()
                    .setCaptureMode(ImageCapture.CAPTURE_MODE_MINIMIZE_LATENCY)
                    .setResolutionSelector(resolution)
                    .build()
                p.unbindAll()
                val cam = p.bindToLifecycle(lifecycleOwner, CameraSelector.DEFAULT_BACK_CAMERA, capture)
                provider = p
                camera = cam
                imageCapture = capture
                // The camera opens asynchronously after binding, and enableTorch()
                // fails ("Camera is not active") until it is open. So switch the
                // torch on each time the camera reaches OPEN, which also covers
                // the camera being reopened after an error or another app.
                // Zoom is applied at the same point for the same reason.
                cam.cameraInfo.cameraState.observe(lifecycleOwner) { state ->
                    state.error?.let { VisionState.log("camera error: code ${it.code}") }
                    if (state.type == CameraState.Type.OPEN) {
                        applyTorch()
                        applyZoom()
                    }
                }
                cam.cameraInfo.zoomState.observe(lifecycleOwner) { z ->
                    VisionState.setZoomRange(z.minZoomRatio, z.maxZoomRatio)
                }
                VisionState.log("camera bound")
                applyPreview()
            } catch (e: Exception) {
                VisionState.log("camera bind failed: ${e.message}")
            }
        }, ContextCompat.getMainExecutor(context))
    }

    /**
     * Shows the live camera view on [surface], or removes it when null. The
     * preview is unbound while nobody looks at it, so the service captures
     * with ImageCapture alone in the background. Call on the main thread.
     */
    fun setPreviewSurface(surface: Preview.SurfaceProvider?) {
        previewSurface = surface
        applyPreview()
    }

    private fun applyPreview() {
        val p = provider ?: return // applied once the camera is bound
        val surface = previewSurface
        if (surface == null) {
            preview?.let { p.unbind(it) }
            preview = null
            return
        }
        val pv = preview ?: try {
            Preview.Builder().setResolutionSelector(resolution).build().also {
                p.bindToLifecycle(lifecycleOwner, CameraSelector.DEFAULT_BACK_CAMERA, it)
                preview = it
            }
        } catch (e: Exception) {
            VisionState.log("live view failed: ${e.message}")
            return
        }
        pv.setSurfaceProvider(surface)
    }

    private fun applyTorch() {
        val cam = camera ?: return
        if (!torch) return
        if (!cam.cameraInfo.hasFlashUnit()) {
            VisionState.log("torch: this camera has no flash unit")
            return
        }
        val result = cam.cameraControl.enableTorch(true)
        result.addListener({
            try {
                result.get()
                VisionState.log("torch on")
            } catch (e: Exception) {
                VisionState.log("torch failed: ${e.cause?.message ?: e.message}")
            }
        }, ContextCompat.getMainExecutor(context))
    }

    /**
     * Sets the camera zoom ratio (1 = no zoom). Zoom crops on the sensor at
     * full resolution before the frame is scaled to the capture size, so a
     * distant label gets more pixels, unlike cropping the captured image.
     * The live view shows the zoomed framing. Call on the main thread.
     */
    fun setZoom(ratio: Float) {
        zoom = ratio
        applyZoom()
    }

    private fun applyZoom() {
        val cam = camera ?: return
        val range = cam.cameraInfo.zoomState.value
        val ratio = if (range == null) zoom else zoom.coerceIn(range.minZoomRatio, range.maxZoomRatio)
        // Fails harmlessly if the camera is not open yet; re-applied on OPEN.
        cam.cameraControl.setZoomRatio(ratio)
    }

    /** Releases the camera and recognizers. Call on the main thread. */
    fun stop() {
        imageCapture = null
        preview = null
        camera = null
        provider?.unbindAll()
        provider = null
        textRecognizer.close()
        barcodeScanner.close()
        cameraExecutor.shutdown()
    }

    /**
     * Captures one frame and reads the label. Blocking; never call on the main
     * thread. Any camera or recognition failure gives the spec's "fault" reading.
     */
    fun read(parser: LabelParser, timeoutMs: Long): LabelReading {
        val deadline = System.nanoTime() + TimeUnit.MILLISECONDS.toNanos(timeoutMs)
        fun remainingMs() = TimeUnit.NANOSECONDS.toMillis(deadline - System.nanoTime()).coerceAtLeast(1)

        if (!readLock.tryLock(timeoutMs, TimeUnit.MILLISECONDS)) {
            VisionState.log("read timed out waiting for a previous read")
            return LabelReading.FAULT_READING
        }
        try {
            val capture = imageCapture ?: throw IllegalStateException("camera not ready")
            val bitmap = captureUpright(capture, remainingMs())
            val upright = InputImage.fromBitmap(bitmap, 0)
            val barcodeTask = barcodeScanner.process(upright) // works at any rotation
            val firstText = textRecognizer.process(upright)
            val codes = Tasks.await(barcodeTask, remainingMs(), TimeUnit.MILLISECONDS)
            val barcodes = codes.mapNotNull { code ->
                code.boundingBox?.let { BarcodeBox(code.rawValue, it.left, it.top, it.right, it.bottom) }
            }

            // Tilted labels are handled by the parser's deskew. Text turned
            // sideways or upside down is often not recognised at all, so if
            // the upright pass does not read the whole label, OCR is repeated
            // with the image turned by 90/270/180 degrees and the best result
            // is kept. Stops early on success or when time runs out.
            var lines = toLines(Tasks.await(firstText, remainingMs(), TimeUnit.MILLISECONDS))
            var reading = parser.parse(lines, barcodes)
            var turned = 0
            for (degrees in RETRY_ROTATIONS) {
                if (reading.readingResult == LabelReading.SUCCESS) break
                if (remainingMs() < MIN_RETRY_BUDGET_MS) {
                    VisionState.log("no time left to try other label orientations")
                    break
                }
                val text = try {
                    Tasks.await(
                        textRecognizer.process(InputImage.fromBitmap(bitmap, degrees)),
                        remainingMs(), TimeUnit.MILLISECONDS,
                    )
                } catch (e: TimeoutException) {
                    VisionState.log("OCR at $degrees° timed out")
                    break
                }
                val candidateLines = toLines(text)
                val candidate = parser.parse(candidateLines, barcodes)
                if (candidate.score > reading.score) {
                    reading = candidate
                    lines = candidateLines
                    turned = degrees
                }
            }

            val details = StringBuilder(reading.toJson().toString(2))
            if (turned != 0) details.append("\n(read with the image turned $turned°)")
            details.append("\n\nOCR lines:\n")
            lines.forEach { details.append("  ").append(it.text).append("\n") }
            details.append("Barcodes:\n")
            barcodes.forEach { details.append("  ").append(it.rawValue).append("\n") }
            if (barcodes.isEmpty()) details.append("  (none decoded)\n")
            VisionState.setLastRead(downscale(bitmap, 960), details.toString())
            return reading
        } catch (e: Exception) {
            VisionState.log("read failed: ${e.javaClass.simpleName}: ${e.message}")
            VisionState.setLastRead(null, "fault: ${e.message}")
            return LabelReading.FAULT_READING
        } finally {
            readLock.unlock()
        }
    }

    /** OCR lines with their rotated corner points (falls back to the box). */
    private fun toLines(text: Text): List<TextBox> = text.textBlocks.flatMap { it.lines }.mapNotNull { line ->
        val corners = line.cornerPoints
        when {
            corners != null && corners.size == 4 ->
                TextBox(line.text, corners.map { Pt(it.x.toFloat(), it.y.toFloat()) })
            else -> line.boundingBox?.let { TextBox(line.text, it.left, it.top, it.right, it.bottom) }
        }
    }

    private fun captureUpright(capture: ImageCapture, timeoutMs: Long): Bitmap {
        val result = CompletableFuture<Bitmap>()
        capture.takePicture(cameraExecutor, object : ImageCapture.OnImageCapturedCallback() {
            override fun onCaptureSuccess(image: ImageProxy) {
                try {
                    result.complete(rotate(image.toBitmap(), image.imageInfo.rotationDegrees))
                } catch (e: Exception) {
                    result.completeExceptionally(e)
                } finally {
                    image.close()
                }
            }

            override fun onError(exception: ImageCaptureException) {
                result.completeExceptionally(exception)
            }
        })
        return result.get(timeoutMs, TimeUnit.MILLISECONDS)
    }

    private fun rotate(bitmap: Bitmap, degrees: Int): Bitmap {
        if (degrees == 0) return bitmap
        val m = Matrix().apply { postRotate(degrees.toFloat()) }
        return Bitmap.createBitmap(bitmap, 0, 0, bitmap.width, bitmap.height, m, true)
    }

    private fun downscale(bitmap: Bitmap, maxSide: Int): Bitmap {
        val scale = maxSide.toFloat() / maxOf(bitmap.width, bitmap.height)
        if (scale >= 1f) return bitmap
        return Bitmap.createScaledBitmap(bitmap, (bitmap.width * scale).toInt(), (bitmap.height * scale).toInt(), true)
    }

    companion object {
        /** Extra OCR orientations, in order, when the upright pass is incomplete. */
        private val RETRY_ROTATIONS = listOf(90, 270, 180)

        /** Do not start another OCR pass with less time than this left. */
        private const val MIN_RETRY_BUDGET_MS = 700L
    }
}
