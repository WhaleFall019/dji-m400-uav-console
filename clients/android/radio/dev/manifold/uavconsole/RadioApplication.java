package dev.manifold.uavconsole;

import android.app.Application;
import android.content.Context;
import android.os.SystemClock;
import android.util.Log;
import android.webkit.WebResourceRequest;
import android.webkit.WebResourceResponse;

import org.json.JSONException;
import org.json.JSONObject;

import java.io.ByteArrayInputStream;
import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.util.Collections;
import java.util.concurrent.Executors;
import java.util.concurrent.ScheduledExecutorService;
import java.util.concurrent.TimeUnit;

import com.cySdkyc.clx.Helper;

import dji.open.pilot.client.manager.ServerState;
import dji.sdk.keyvalue.value.common.ComponentIndexType;
import dji.sdk.keyvalue.value.mop.PipelineDeviceType;
import dji.sdk.keyvalue.value.mop.PipelineState;
import dji.sdk.keyvalue.value.mop.TransmissionControlType;
import dji.v5.common.error.IDJIError;
import dji.v5.common.register.DJISDKInitEvent;
import dji.v5.manager.SDKManager;
import dji.v5.manager.interfaces.IPipelineManager;
import dji.v5.manager.interfaces.SDKManagerCallback;
import dji.v5.manager.mop.DataResult;
import dji.v5.manager.mop.Pipeline;
import dji.v5.manager.mop.PipelineManager;

public final class RadioApplication extends Application implements ConsoleTransport {
    private volatile CameraPanel cameraPanel;
    @Override public android.view.View createCameraView(android.app.Activity activity,android.webkit.WebView web) {
        cameraPanel = new CameraPanel(activity,web); return cameraPanel;
    }
    @Override public void updateVision(String json) { if (cameraPanel != null) cameraPanel.updateUiVision(json); }
    @Override public void prepareVisionCamera(java.util.function.Consumer<String> callback) {
        if (cameraPanel == null) callback.accept("相机预览尚未就绪。"); else cameraPanel.prepareWide(callback);
    }
    @Override public void destroyCameraView() { if (cameraPanel != null) cameraPanel.stop(); cameraPanel=null; }
    private static final String TAG = "M400UavRadio";
    private static final int CHANNEL = 8896;
    private static final byte[] REQUEST = "UAV_STATUS\n".getBytes(StandardCharsets.US_ASCII);
    private static final int MAX_REPLY_BYTES = 32768;
    private final Object channelLock = new Object();
    private final ScheduledExecutorService worker = Executors.newSingleThreadScheduledExecutor();
    private volatile boolean active;
    private volatile boolean aircraftConnected;
    private volatile Sample latest;
    private volatile String unavailable = "等待 DJI MSDK 注册";

    // Helper.install loads the DJI runtime after Android creates this Application.
    private static final class Mop {
        static final ComponentIndexType PORT = ComponentIndexType.PORT_3;
        static final PipelineDeviceType DEVICE = PipelineDeviceType.PAYLOAD;
        static final TransmissionControlType MODE = TransmissionControlType.STABLE;
    }

    private static final class Sample {
        final String json;
        final long receivedAt;

        Sample(String json) {
            this.json = json;
            this.receivedAt = SystemClock.elapsedRealtime();
        }
    }

    @Override
    protected void attachBaseContext(Context base) {
        super.attachBaseContext(base);
        Helper.install(this);
    }

    @Override
    public void onCreate() {
        super.onCreate();
        SDKManager.getInstance().init(this, new SDKManagerCallback() {
            @Override public void onInitProcess(DJISDKInitEvent event, int progress) {
                if (event == DJISDKInitEvent.INITIALIZE_COMPLETE) {
                    SDKManager.getInstance().registerApp();
                }
            }
            @Override public void onRegisterSuccess() {
                unavailable = "等待 M400 连接";
                Log.i(TAG, "DJI MSDK registered");
            }
            @Override public void onRegisterFailure(IDJIError error) {
                unavailable = "DJI MSDK 注册未通过";
                Log.w(TAG, "DJI MSDK registration failed: " + (error == null ? "unknown" : error.errorCode()));
            }
            @Override public void onProductConnect(int productId) {
                aircraftConnected = true;
                Log.i(TAG, "DJI product connected");
            }
            @Override public void onProductDisconnect(int productId) {
                aircraftConnected = false;
                latest = null;
                unavailable = "遥控器与飞机已断开";
                Log.i(TAG, "DJI product disconnected");
            }
            @Override public void onProductChanged(int productId) { latest = null; }
            @Override public void onDatabaseDownloadProgress(long progress, long total) {}
            @Override public void onRemoteServerStateUpdated(ServerState state) {}
            @Override public void onRemoteServerCompatibleError(IDJIError error) {}
        });
        worker.scheduleWithFixedDelay(this::sample, 0, 1000, TimeUnit.MILLISECONDS);
    }

    @Override public String caption() { return "DJI 图传 · 实机任务控制"; }
    @Override public void start() { active = true; if (cameraPanel != null) cameraPanel.start(); }

    @Override public void stop() {
        if (cameraPanel != null) cameraPanel.stop();
        active = false;
        latest = null;
        worker.execute(() -> { synchronized (channelLock) { disconnect(); } });
    }

    private void disconnect() {
        if (SDKManager.getInstance().isRegistered() &&
                PipelineManager.getInstance().getPipelines().containsKey(CHANNEL)) {
            PipelineManager.getInstance().disconnectPipeline(Mop.PORT, CHANNEL, Mop.DEVICE, Mop.MODE);
        }
    }

    private void sample() {
        if (!active || !aircraftConnected || !SDKManager.getInstance().isRegistered()) return;
        try {
            JSONObject status = new JSONObject(exchange(REQUEST));
            if (!status.has("flight_state") || status.has("error")) throw new IOException("Invalid console status");
            if (active && aircraftConnected) {
                if (latest == null) Log.i(TAG, "Manifold status received over MOP");
                latest = new Sample(status.toString());
                CameraPanel panel=cameraPanel;
                JSONObject vision=status.optJSONObject("vision");
                if(panel!=null && vision!=null)panel.updateVision(vision.toString());
            }
        } catch (IOException | JSONException | RuntimeException error) {
            latest = null;
            if (!"等待妙算的 UAV 状态通道".equals(unavailable)) {
                Log.w(TAG, "Manifold MOP status unavailable: " + error.getMessage());
                unavailable = "等待妙算的 UAV 状态通道";
            }
            synchronized (channelLock) { disconnect(); }
        }
    }

    private String exchange(byte[] request) throws IOException {
        synchronized (channelLock) {
            IPipelineManager manager = PipelineManager.getInstance();
            Pipeline pipeline = manager.getPipelines().get(CHANNEL);
            if (pipeline == null || pipeline.getPipelineState() != PipelineState.CONNECTED) {
                IDJIError error = manager.connectPipeline(Mop.PORT, CHANNEL, Mop.DEVICE, Mop.MODE);
                if (error != null) {
                    throw new IOException("MOP connection rejected: " + error.errorCode() + " " + error.description());
                }
                pipeline = manager.getPipelines().get(CHANNEL);
            }
            if (pipeline == null) throw new IOException("MOP pipeline unavailable");
            DataResult sent = pipeline.writeData(request);
            if (sent.getError() != null || sent.getLength() != request.length) throw new IOException("MOP write failed");
            return readLine(pipeline);
        }
    }

    @Override
    public String request(String id, String path, String body) {
        try {
            JSONObject command = new JSONObject(body);
            JSONObject payload = new JSONObject().put("id", id).put("path", path).put("body", command);
            long retryMs = path.equals("/api/m400/record/upload") && !command.optString("op").equals("finish") ? 30 : 500;
            // JSON permits unescaped slashes; avoid doubling base64 '/' bytes.
            String json = payload.toString().replace("\\/", "/");
            byte[] packet = ("UAV_RPC " + json + "\n").getBytes(StandardCharsets.UTF_8);
            if (packet.length > 8192) throw new IOException("请求过长。请缩短指令。");
            long deadline = SystemClock.elapsedRealtime() + 450000;
            while (SystemClock.elapsedRealtime() < deadline && !Thread.currentThread().isInterrupted()) {
                if (!active || !aircraftConnected) throw new IOException("遥控器与飞机连接已断开，请核对执行状态。");
                try {
                    JSONObject reply = new JSONObject(exchange(packet));
                    if (id.equals(reply.optString("id")) && reply.optBoolean("done")) return reply.toString();
                } catch (IOException | JSONException error) {
                    synchronized (channelLock) { disconnect(); }
                }
                Thread.sleep(retryMs);
            }
            throw new IOException("等待妙算回执超时，请核对执行状态。");
        } catch (IOException | JSONException | InterruptedException error) {
            return "{\"status\":502,\"body\":{\"error\":" + JSONObject.quote(error.getMessage()) + "}}";
        }
    }

    private static String readLine(Pipeline pipeline) throws IOException {
        byte[] chunk = new byte[MAX_REPLY_BYTES];
        ByteArrayOutputStream response = new ByteArrayOutputStream();
        while (response.size() < MAX_REPLY_BYTES) {
            DataResult result = pipeline.readData(chunk);
            int count = result.getLength();
            if (result.getError() != null || count <= 0 || count > chunk.length ||
                    response.size() + count > MAX_REPLY_BYTES) break;
            for (int index = 0; index < count; index++) {
                if (chunk[index] == '\n') {
                    response.write(chunk, 0, index);
                    return new String(response.toByteArray(), StandardCharsets.UTF_8);
                }
            }
            response.write(chunk, 0, count);
        }
        throw new IOException("Incomplete MOP response");
    }

    @Override
    public WebResourceResponse respond(WebResourceRequest request) {
        if ("GET".equals(request.getMethod()) && "/api/m4e/status".equals(request.getUrl().getPath())) {
            Sample status = latest;
            if (aircraftConnected && status != null && SystemClock.elapsedRealtime() - status.receivedAt < 3000) {
                return response(200, "OK", status.json);
            }
            return response(503, "Unavailable", "{\"error\":" + JSONObject.quote(unavailable) + "}");
        }
        return response(405, "Method not allowed", "{\"error\":\"此请求需要通过应用图传通道提交。\"}");
    }

    private static WebResourceResponse response(int status, String reason, String json) {
        return new WebResourceResponse("application/json", "UTF-8", status, reason,
                Collections.singletonMap("Cache-Control", "no-store"),
                new ByteArrayInputStream(json.getBytes(StandardCharsets.UTF_8)));
    }
}
