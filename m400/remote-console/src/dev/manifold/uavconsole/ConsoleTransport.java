package dev.manifold.uavconsole;

import android.webkit.WebResourceRequest;
import android.webkit.WebResourceResponse;

interface ConsoleTransport {
    String caption();
    void start();
    void stop();
    WebResourceResponse respond(WebResourceRequest request);
    String request(String id, String path, String body);
}
