package dev.manifold.uavconsole;

import android.app.Activity;
import android.content.ActivityNotFoundException;
import android.content.Intent;
import android.graphics.Color;
import android.net.Uri;
import android.os.Bundle;
import android.view.View;
import android.webkit.ValueCallback;
import android.webkit.WebChromeClient;
import android.webkit.WebResourceRequest;
import android.webkit.WebResourceResponse;
import android.webkit.WebSettings;
import android.webkit.WebView;
import android.webkit.WebViewClient;
import android.webkit.JavascriptInterface;
import android.widget.LinearLayout;
import android.widget.TextView;

import java.io.IOException;
import java.util.Collections;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import org.json.JSONObject;

public final class ConsoleActivity extends Activity {
    private static final String CONSOLE_URL = "http://127.0.0.1:18104/m400/";
    private static final int PICK_RECORDING = 1;
    private ValueCallback<Uri[]> recording;
    private WebView console;
    private ConsoleTransport transport;
    private final ExecutorService requests = Executors.newFixedThreadPool(3);
    private final ExecutorService priorityRequests = Executors.newSingleThreadExecutor();
    private final ExecutorService visionRequests = Executors.newSingleThreadExecutor();

    public final class RadioBridge {
        @JavascriptInterface
        public void request(String id, String path, String body) {
            if (!id.matches("[a-f0-9]{32}")) return;
            ExecutorService executor = path.equals("/api/m400/emergency-land") ? priorityRequests
                : path.startsWith("/api/m400/vision/") && (path.endsWith("/ping") || path.endsWith("/stop")) ? visionRequests : requests;
            executor.execute(() -> {
                String response;
                try {
                    response = transport.request(id, path, body);
                } catch (RuntimeException error) {
                    response = "{\"status\":502,\"body\":{\"error\":\"图传请求中断，请核对执行状态。\"}}";
                }
                final String reply = response;
                runOnUiThread(() -> {
                    if (!isDestroyed()) console.evaluateJavascript(
                        "window.uavReply(" + JSONObject.quote(id) + "," + reply + ")", null);
                });
            });
        }
        @JavascriptInterface
        public void updateVision(String json) {
            if (json != null && json.length() < 20000) transport.updateVision(json);
        }
        @JavascriptInterface
        public void prepareVisionCamera(String id) {
            if (!id.matches("[a-f0-9]{32}")) return;
            runOnUiThread(() -> transport.prepareVisionCamera(error -> runOnUiThread(() -> {
                if (!isDestroyed()) console.evaluateJavascript("window.uavCameraReady("+JSONObject.quote(id)+","+JSONObject.quote(error)+")",null);
            })));
        }
    }

    @Override
    public void onCreate(Bundle state) {
        super.onCreate(state);
        LinearLayout layout = new LinearLayout(this);
        layout.setOrientation(LinearLayout.VERTICAL);
        TextView connection = new TextView(this);
        if (getApplication() instanceof ConsoleTransport) {
            transport = (ConsoleTransport) getApplication();
        }
        connection.setText(transport == null ? "联调版 · 通过 Mac 连接妙算" : transport.caption());
        connection.setTextColor(Color.rgb(56, 75, 103));
        connection.setBackgroundColor(Color.rgb(233, 240, 249));
        int padding = Math.round(getResources().getDisplayMetrics().density * 8);
        connection.setPadding(padding * 2, padding, padding * 2, padding);
        layout.addView(connection);

        console = new WebView(this);
        if ((getApplicationInfo().flags & android.content.pm.ApplicationInfo.FLAG_DEBUGGABLE) != 0) {
            WebView.setWebContentsDebuggingEnabled(true);
        }
        WebSettings settings = console.getSettings();
        settings.setJavaScriptEnabled(true);
        settings.setAllowFileAccess(false);
        settings.setAllowContentAccess(true);
        settings.setMixedContentMode(WebSettings.MIXED_CONTENT_NEVER_ALLOW);
        settings.setJavaScriptCanOpenWindowsAutomatically(false);
        if (transport != null) console.addJavascriptInterface(new RadioBridge(), "UavNative");
        console.setOverScrollMode(View.OVER_SCROLL_IF_CONTENT_SCROLLS);
        console.setWebViewClient(new WebViewClient() {
            @Override
            public boolean shouldOverrideUrlLoading(WebView view, WebResourceRequest request) {
                return !CONSOLE_URL.equals(request.getUrl().toString());
            }

            @Override
            public WebResourceResponse shouldInterceptRequest(WebView view, WebResourceRequest request) {
                if (!request.isForMainFrame() || !CONSOLE_URL.equals(request.getUrl().toString())) {
                    return transport == null ? null : transport.respond(request);
                }
                try {
                    return new WebResourceResponse("text/html", "UTF-8", 200, "OK",
                            Collections.singletonMap("Cache-Control", "no-store"),
                            getAssets().open("console.html"));
                } catch (IOException missing) {
                    return new WebResourceResponse("text/plain", "UTF-8", 500, "Missing console",
                            Collections.emptyMap(), null);
                }
            }
        });
        console.setWebChromeClient(new WebChromeClient() {
            @Override
            public boolean onShowFileChooser(WebView view, ValueCallback<Uri[]> callback, FileChooserParams params) {
                if (recording != null) recording.onReceiveValue(null);
                recording = callback;
                Intent picker = new Intent(Intent.ACTION_OPEN_DOCUMENT)
                        .addCategory(Intent.CATEGORY_OPENABLE).setType("audio/*");
                try {
                    startActivityForResult(picker, PICK_RECORDING);
                } catch (ActivityNotFoundException unavailable) {
                    recording.onReceiveValue(null);
                    recording = null;
                }
                return true;
            }
        });
        LinearLayout content = new LinearLayout(this);
        content.setOrientation(LinearLayout.HORIZONTAL);
        View camera = transport == null ? null : transport.createCameraView(this, console);
        if (camera != null) content.addView(camera,new LinearLayout.LayoutParams(0,LinearLayout.LayoutParams.MATCH_PARENT,0.46f));
        content.addView(console,new LinearLayout.LayoutParams(0,LinearLayout.LayoutParams.MATCH_PARENT,0.54f));
        layout.addView(content, new LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT,0,1f));
        setContentView(layout);
        console.loadUrl(CONSOLE_URL);
    }

    @Override
    protected void onStart() {
        super.onStart();
        console.onResume();
        if (transport != null) transport.start();
    }

    @Override
    protected void onStop() {
        if (transport != null) transport.stop();
        console.onPause();
        super.onStop();
    }

    @Override
    protected void onActivityResult(int requestCode, int resultCode, Intent data) {
        super.onActivityResult(requestCode, resultCode, data);
        if (requestCode == PICK_RECORDING && recording != null) {
            recording.onReceiveValue(WebChromeClient.FileChooserParams.parseResult(resultCode, data));
            recording = null;
        }
    }

    @Override
    protected void onDestroy() {
        requests.shutdownNow();
        priorityRequests.shutdownNow();
        visionRequests.shutdownNow();
        if (transport != null) transport.destroyCameraView();
        if (recording != null) {
            recording.onReceiveValue(null);
            recording = null;
        }
        if (console != null) console.destroy();
        super.onDestroy();
    }
}
