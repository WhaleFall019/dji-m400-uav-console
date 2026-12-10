package dev.manifold.uavconsole;

import android.app.Activity;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.graphics.RectF;
import android.graphics.SurfaceTexture;
import android.os.Handler;
import android.os.Looper;
import android.os.SystemClock;
import android.view.MotionEvent;
import android.view.Surface;
import android.view.TextureView;
import android.view.View;
import android.webkit.WebView;
import android.widget.FrameLayout;
import android.widget.LinearLayout;
import android.widget.TextView;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.function.Consumer;
import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;
import dji.sdk.keyvalue.key.CameraKey;
import dji.sdk.keyvalue.key.KeyTools;
import dji.sdk.keyvalue.value.camera.CameraVideoStreamSourceType;
import dji.sdk.keyvalue.value.common.ComponentIndexType;
import dji.sdk.keyvalue.value.flightassistant.VisionAssistDirection;
import dji.v5.common.callback.CommonCallbacks;
import dji.v5.common.error.IDJIError;
import dji.v5.manager.KeyManager;
import dji.v5.manager.SDKManager;
import dji.v5.manager.datacenter.MediaDataCenter;
import dji.v5.manager.interfaces.ICameraStreamManager;
import dji.v5.lib.codec.model.FrameInfo;

/** Video uses the RC's DJI decoder; only detection metadata crosses MOP. */
final class CameraPanel extends LinearLayout {
    private final Handler main = new Handler(Looper.getMainLooper());
    private final WebView web;
    private final TextureView video;
    private final Boxes overlay;
    private final View forwardCover;
    private final TextView caption;
    private ICameraStreamManager manager;
    private Surface surface;
    private ComponentIndexType camera;
    private List<ComponentIndexType> available = new ArrayList<>();
    private boolean running;
    private boolean listening;
    private int cameraPosition = 7;
    private int videoWidth,videoHeight;
    private long videoFrameAt;
    private boolean wide;
    private JSONObject vision = new JSONObject();
    private long detectionAt;
    private String detectionFrame = "";
    private boolean forwardLocked,forwardPending,assistListening;
    private Boolean assistEnabled;
    private long forwardAttemptAt,forwardLockedAt,forwardGeneration;
    private String forwardError="";
    private boolean stopOverlayPending;

    private final ICameraStreamManager.VisionAssistStatusListener assistListener = new ICameraStreamManager.VisionAssistStatusListener() {
        @Override public void onVisionAssistEnabled(boolean enabled) {
            main.post(() -> {assistEnabled=enabled;if(enabled)invalidateForward("视觉辅助已切换，正在重新锁定前向画面");});
        }
        @Override public void onVisionAssistViewDirectionRangeUpdated(List<VisionAssistDirection> directions) {}
        @Override public void onVisionAssistViewDirectionUpdated(VisionAssistDirection direction) {
            main.post(() -> {if(Boolean.TRUE.equals(assistEnabled) && direction!=VisionAssistDirection.FRONT)
                invalidateForward("画面方向已变化，正在恢复前向 FPV");});
        }
    };

    private final ICameraStreamManager.AvailableCameraUpdatedListener cameraListener = new ICameraStreamManager.AvailableCameraUpdatedListener() {
        @Override public void onAvailableCameraUpdated(List<ComponentIndexType> cameras) {
            main.post(() -> { available=new ArrayList<>(cameras);bindCamera(); });
        }
        // Implement explicitly: the runtime SDK declares this callback abstract.
        @Override public void onCameraStreamEnableUpdate(Map<ComponentIndexType,Boolean> enabled) {
            main.post(() -> { if(camera!=null && Boolean.FALSE.equals(enabled.get(camera))) {
                videoFrameAt=0;invalidateForward("相机视频流已中断");
            }});
        }
    };
    private final Runnable tick = new Runnable() {
        @Override public void run() {
            if (!running) return;
            try {
                if (SDKManager.getInstance().isRegistered()) {
                    if (manager == null) manager = MediaDataCenter.getInstance().getCameraStreamManager();
                    if (!listening) { manager.addAvailableCameraUpdatedListener(cameraListener); listening=true; }
                    if (!assistListening) {manager.addVisionAssistStatusListener(assistListener);assistListening=true;}
                    if (camera != null) {
                        FrameInfo info=manager.getAircraftStreamFrameInfo(camera);
                        if (info != null) { videoWidth=info.width;videoHeight=info.height; }
                        wide=camera==ComponentIndexType.FPV || KeyManager.getInstance().getValue(KeyTools.createKey(CameraKey.KeyCameraVideoStreamSource,camera))==CameraVideoStreamSourceType.WIDE_CAMERA;
                        if(camera==ComponentIndexType.FPV)ensureForwardView();
                    }
                }
                overlay.setVisibility(freshBoxes()?View.VISIBLE:View.INVISIBLE);overlay.invalidate();
                updateForwardCover();
                String state=videoFrameAt>0 && SystemClock.elapsedRealtime()-videoFrameAt<1500 ? "实时相机画面"+(camera==ComponentIndexType.FPV?" · 前向 FPV 已锁定":wide?" · 广角":" · 开启识别时切换广角") : "等待相机视频流";
                if(camera==ComponentIndexType.FPV && !forwardLocked)state=forwardError.isEmpty()?"正在锁定前向 FPV":forwardError;
                boolean recognizing=vision.optBoolean("recognition_active");
                caption.setText(state + (recognizing?" · 人员识别任务中":" · 未开启识别")
                    + (recognizing?"\n语音说出人员编号，例如：跟踪3号":"\n语音说：开始人员识别"));
            } catch (RuntimeException error) { caption.setText("相机连接暂不可用"); }
            main.postDelayed(this,500);
        }
    };

    CameraPanel(Activity activity,WebView web) {
        super(activity);this.web=web;setOrientation(VERTICAL);setBackgroundColor(Color.rgb(13,20,30));
        caption=new TextView(activity);caption.setTextColor(Color.WHITE);caption.setTextSize(13);caption.setPadding(16,12,16,12);
        caption.setText("等待飞机相机连接");addView(caption);
        FrameLayout frame=new FrameLayout(activity);
        video=new TextureView(activity);frame.addView(video,new FrameLayout.LayoutParams(-1,-1));
        overlay=new Boxes(activity);frame.addView(overlay,new FrameLayout.LayoutParams(-1,-1));
        forwardCover=new View(activity);forwardCover.setBackgroundColor(Color.BLACK);
        frame.addView(forwardCover,new FrameLayout.LayoutParams(-1,-1));
        addView(frame,new LinearLayout.LayoutParams(-1,0,1));
        video.setSurfaceTextureListener(new TextureView.SurfaceTextureListener() {
            @Override public void onSurfaceTextureAvailable(SurfaceTexture texture,int width,int height) { if(running) bindCamera(); }
            @Override public void onSurfaceTextureSizeChanged(SurfaceTexture texture,int width,int height) { bindCamera(); }
            @Override public boolean onSurfaceTextureDestroyed(SurfaceTexture texture) { releaseSurface();return true; }
            @Override public void onSurfaceTextureUpdated(SurfaceTexture texture) { videoFrameAt=SystemClock.elapsedRealtime(); }
        });
    }

    void start() { if(running)return;running=true;main.post(tick);bindCamera(); }
    void stop() {
        running=false;main.removeCallbacks(tick);
        if(manager!=null && listening) {try {manager.removeAvailableCameraUpdatedListener(cameraListener);} catch(RuntimeException ignored) {} listening=false;}
        if(manager!=null && assistListening) {try {manager.removeVisionAssistStatusListener(assistListener);}catch(RuntimeException ignored){}assistListening=false;}
        forwardGeneration++;forwardPending=false;invalidateForward("相机预览已停止");
        releaseSurface();videoFrameAt=0;overlay.invalidate();
    }
    private void releaseSurface() {
        if(surface!=null) {
            try {if(manager!=null)manager.removeCameraStreamSurface(surface);} catch(RuntimeException ignored) {}
            surface.release();surface=null;
        }
    }
    private ComponentIndexType matchingCamera() {
        if(cameraPosition==0 || cameraPosition==7) return available.contains(ComponentIndexType.FPV)?ComponentIndexType.FPV:null;
        ComponentIndexType legacy=cameraPosition==1?ComponentIndexType.LEFT_OR_MAIN:
            cameraPosition==2?ComponentIndexType.RIGHT:cameraPosition==3?ComponentIndexType.UP:ComponentIndexType.UNKNOWN;
        ComponentIndexType port=cameraPosition==1?ComponentIndexType.PORT_1:
            cameraPosition==2?ComponentIndexType.PORT_2:cameraPosition==3?ComponentIndexType.PORT_3:ComponentIndexType.UNKNOWN;
        if(available.contains(legacy))return legacy;
        return available.contains(port)?port:null;
    }
    private void bindCamera() {
        if(!running || manager==null || !video.isAvailable())return;
        ComponentIndexType next=matchingCamera();
        if(next==null) {releaseSurface();camera=null;forwardGeneration++;forwardPending=false;invalidateForward("等待前向相机");return;}
        if(camera!=next) {releaseSurface();camera=next;videoFrameAt=0;forwardGeneration++;forwardPending=false;invalidateForward("");}
        if(surface==null)surface=new Surface(video.getSurfaceTexture());
        if(video.getWidth()>0 && video.getHeight()>0)manager.putCameraStreamSurface(camera,surface,
            video.getWidth(),video.getHeight(),ICameraStreamManager.ScaleType.CENTER_INSIDE);
        if(camera==ComponentIndexType.FPV)ensureForwardView();
    }
    private void updateForwardCover() {
        boolean waiting=camera==null || camera==ComponentIndexType.FPV && (!forwardLocked || videoFrameAt<forwardLockedAt);
        forwardCover.setVisibility(waiting?View.VISIBLE:View.GONE);
    }
    private void invalidateForward(String reason) {
        boolean changed=forwardLocked;forwardLocked=false;forwardError=reason;updateForwardCover();
        if(changed)web.evaluateJavascript("window.uavForwardViewChanged&&window.uavForwardViewChanged(false,"+JSONObject.quote(reason)+")",null);
    }
    private void ensureForwardView() {
        if(!running || camera!=ComponentIndexType.FPV || manager==null || forwardLocked || forwardPending)return;
        long now=SystemClock.elapsedRealtime();if(now-forwardAttemptAt<3000)return;
        forwardAttemptAt=now;forwardPending=true;final long generation=++forwardGeneration;
        main.postDelayed(() -> {
            if(running && generation==forwardGeneration && forwardPending) {
                forwardGeneration++;forwardPending=false;invalidateForward("前向 FPV 确认超时，正在重试");
            }
        },5000);
        CommonCallbacks.CompletionCallback select=new CommonCallbacks.CompletionCallback() {
            private void disable() {main.post(() -> disableAssist(generation));}
            @Override public void onSuccess(){disable();}
            @Override public void onFailure(IDJIError error){disable();}
        };
        try {manager.setVisionAssistViewDirection(VisionAssistDirection.FRONT,select);}
        catch(RuntimeException error){disableAssist(generation);}
    }
    private void disableAssist(long generation) {
        if(!running || generation!=forwardGeneration || camera!=ComponentIndexType.FPV)return;
        try {manager.enableVisionAssist(false,new CommonCallbacks.CompletionCallback() {
            @Override public void onSuccess(){main.post(() -> {
                if(!running || generation!=forwardGeneration || camera!=ComponentIndexType.FPV)return;
                forwardPending=false;assistEnabled=false;forwardLocked=true;forwardError="";
                forwardLockedAt=SystemClock.elapsedRealtime();updateForwardCover();
                web.evaluateJavascript("window.uavForwardViewChanged&&window.uavForwardViewChanged(true,\"\")",null);
            });}
            @Override public void onFailure(IDJIError error){main.post(() -> {
                if(generation!=forwardGeneration)return;forwardPending=false;
                invalidateForward("前向 FPV 锁定未确认："+error.description());
            });}
        });}catch(RuntimeException error){forwardPending=false;invalidateForward("前向 FPV 锁定失败，等待重试");}
    }
    void updateVision(String json) {
        main.post(() -> {
            try {
                JSONObject next=new JSONObject(json);
                if(!next.optBoolean("recognition_active"))stopOverlayPending=false;
                if(stopOverlayPending && next.optBoolean("recognition_active"))return;
                String key=next.optString("epoch")+":"+next.optLong("frame");
                if(!key.equals(detectionFrame)) {detectionFrame=key;detectionAt=SystemClock.elapsedRealtime();}
                vision=next;
                int position=next.optInt("camera_position",cameraPosition);
                if(position!=cameraPosition) {cameraPosition=position;releaseSurface();camera=null;bindCamera();}
                overlay.setVisibility(freshBoxes()?View.VISIBLE:View.INVISIBLE);overlay.invalidate();
            } catch(JSONException ignored) {}
        });
    }
    // Aircraft metadata arrives directly from MOP. UI polling must not replay
    // an older positive frame, but an acknowledged stop clears boxes at once.
    void updateUiVision(String json) {
        main.post(() -> {
            try {
                JSONObject state=new JSONObject(json);
                if(state.optBoolean("ui_recognition_start"))stopOverlayPending=false;
                if(state.optBoolean("ui_stop_pending")) {
                    stopOverlayPending=true;vision=state;
                    overlay.setVisibility(View.INVISIBLE);overlay.invalidate();
                }
            } catch(JSONException ignored) {}
        });
    }
    void prepareWide(Consumer<String> callback) {
        if(!running || camera==null || manager==null || videoFrameAt==0 || SystemClock.elapsedRealtime()-videoFrameAt>1500) {
            callback.accept("相机实时画面尚未就绪，请先连接飞机和相机。");return;
        }
        if(camera==ComponentIndexType.FPV) {
            if(!forwardLocked || videoFrameAt<forwardLockedAt) {
                ensureForwardView();callback.accept("前向 FPV 尚未锁定，请等待相机就绪。");
            } else callback.accept("");
            return;
        }
        try {
            KeyManager.getInstance().setValue(KeyTools.createKey(CameraKey.KeyCameraVideoStreamSource,camera),
                CameraVideoStreamSourceType.WIDE_CAMERA,new CommonCallbacks.CompletionCallback() {
                    @Override public void onSuccess() {callback.accept("");}
                    @Override public void onFailure(IDJIError error) {callback.accept("无法确认广角画面："+error.description());}
                });
        } catch(RuntimeException error) {callback.accept("切换广角相机失败。");}
    }
    private boolean freshBoxes() {
        long now=SystemClock.elapsedRealtime();
        if(camera==ComponentIndexType.FPV && (!forwardLocked || videoFrameAt<forwardLockedAt))return false;
        if(!running || !wide || !vision.optBoolean("recognition_active") || !vision.optBoolean("detecting") || !vision.optBoolean("fresh") || videoFrameAt==0 || now-videoFrameAt>1500 || now-detectionAt>1200)return false;
        double w=vision.optDouble("width"),h=vision.optDouble("height");
        return videoWidth>0 && videoHeight>0 && w>0 && h>0 && Math.abs(w/h-(double)videoWidth/videoHeight)<0.04;
    }
    private final class Boxes extends View {
        private final Paint paint=new Paint(Paint.ANTI_ALIAS_FLAG);
        Boxes(Activity owner) {super(owner);setContentDescription("人员识别框和编号，使用语音指定目标");}
        private RectF box(JSONObject item) {
            float scale=Math.min((float)getWidth()/videoWidth,(float)getHeight()/videoHeight);
            float w=videoWidth*scale,h=videoHeight*scale,left=(getWidth()-w)/2,top=(getHeight()-h)/2;
            float x=(float)item.optDouble("x"),y=(float)item.optDouble("y");
            float bw=(float)item.optDouble("w"),bh=(float)item.optDouble("h");
            return new RectF(left+(x-bw/2)*w,top+(y-bh/2)*h,left+(x+bw/2)*w,top+(y+bh/2)*h);
        }
        @Override protected void onDraw(Canvas canvas) {
            super.onDraw(canvas);if(!freshBoxes())return;
            JSONArray boxes=vision.optJSONArray("targets");if(boxes==null)return;
            for(int i=0;i<boxes.length();i++) {
                JSONObject item=boxes.optJSONObject(i);if(item==null)continue;
                RectF rect=box(item);String id=item.optString("id");
                boolean selected=id.equals(vision.optString("selected_id"))||id.equals(vision.optString("ui_selected_id"));
                paint.setColor(selected?Color.rgb(255,209,74):Color.rgb(62,222,140));paint.setStrokeWidth(selected?5:3);
                paint.setStyle(Paint.Style.STROKE);canvas.drawRect(rect,paint);
                paint.setStyle(Paint.Style.FILL);paint.setTextSize(28);canvas.drawText("人员 "+id,Math.max(4,rect.left),Math.max(30,rect.top-8),paint);
            }
        }
        @Override public boolean onTouchEvent(MotionEvent event) { return false; }

    }
}
