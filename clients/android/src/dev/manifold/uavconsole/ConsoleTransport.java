package dev.manifold.uavconsole;

import android.webkit.WebResourceRequest;
import android.webkit.WebResourceResponse;

interface ConsoleTransport {
    String caption();
    void start();
    void stop();
    WebResourceResponse respond(WebResourceRequest request);
    String request(String id, String path, String body);
    default android.view.View createCameraView(android.app.Activity activity, android.webkit.WebView web) { return null; }
    default void updateVision(String json) {}
    default void prepareVisionCamera(java.util.function.Consumer<String> callback) { callback.accept("相机预览不可用。"); }
    default void destroyCameraView() {}
}
