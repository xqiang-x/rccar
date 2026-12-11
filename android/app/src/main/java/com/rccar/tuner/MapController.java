package com.rccar.tuner;

import android.app.Activity;
import android.graphics.Bitmap;
import android.graphics.Canvas;
import android.graphics.drawable.Drawable;
import android.os.Bundle;

import com.amap.api.maps.AMap;
import com.amap.api.maps.CameraUpdateFactory;
import com.amap.api.maps.MapView;
import com.amap.api.maps.MapsInitializer;
import com.amap.api.maps.model.BitmapDescriptor;
import com.amap.api.maps.model.BitmapDescriptorFactory;
import com.amap.api.maps.model.LatLng;
import com.amap.api.maps.model.LatLngBounds;
import com.amap.api.maps.model.Marker;
import com.amap.api.maps.model.MarkerOptions;
import com.amap.api.maps.model.Polyline;
import com.amap.api.maps.model.PolylineOptions;

import java.util.ArrayList;
import java.util.List;

/** 地图页：点选航点(GCJ-02) → 上传板端；车辆标记由 WGS-84 遥测转换后实时刷新 */
public class MapController {
    public interface Uploader {
        void upload(List<double[]> gcjPoints);
    }

    private final MapView mv;
    private final AMap aMap;
    private final List<LatLng> pts = new ArrayList<>();
    private final List<Marker> markers = new ArrayList<>();
    private Polyline line;
    private Polyline track;
    private Marker carMarker;
    private Marker phoneMarker;
    private boolean follow;
    private boolean firstFix = true;
    private final BitmapDescriptor carIcon;

    public MapController(Activity act, MapView view, Bundle saved) {
        MapsInitializer.updatePrivacyShow(act, true, true);
        MapsInitializer.updatePrivacyAgree(act, true);
        mv = view;
        mv.onCreate(saved);
        aMap = mv.getMap();
        aMap.getUiSettings().setZoomControlsEnabled(false);
        aMap.moveCamera(CameraUpdateFactory.newLatLngZoom(new LatLng(31.2304, 121.4737), 16));
        aMap.setOnMapClickListener(this::addPoint);
        carIcon = BitmapDescriptorFactory.fromBitmap(vectorToBitmap(act, R.drawable.ic_car, 48));
    }

    private static Bitmap vectorToBitmap(Activity act, int res, int px) {
        Drawable d = act.getDrawable(res);
        Bitmap b = Bitmap.createBitmap(px, px, Bitmap.Config.ARGB_8888);
        Canvas c = new Canvas(b);
        d.setBounds(0, 0, px, px);
        d.draw(c);
        return b;
    }

    private void addPoint(LatLng p) {
        pts.add(p);
        Marker m = aMap.addMarker(new MarkerOptions()
                .position(p)
                .icon(BitmapDescriptorFactory.defaultMarker(150))
                .title("航点 " + pts.size()));
        markers.add(m);
        redrawLine();
    }

    public void undo() {
        if (pts.isEmpty()) return;
        pts.remove(pts.size() - 1);
        markers.remove(markers.size() - 1).remove();
        redrawLine();
    }

    public void clear() {
        for (Marker m : markers) m.remove();
        markers.clear();
        pts.clear();
        redrawLine();
    }

    private void redrawLine() {
        if (line != null) line.remove();
        line = null;
        if (pts.size() >= 2) {
            line = aMap.addPolyline(new PolylineOptions()
                    .addAll(pts).color(0xFF34D399).width(6));
        }
    }

    public int pointCount() {
        return pts.size();
    }

    /** 回放行程轨迹（GCJ-02），青色实线；再点清除 */
    public boolean showTrack(List<LatLng> points) {
        clearTrack();
        if (points == null || points.size() < 2) return false;
        track = aMap.addPolyline(new PolylineOptions()
                .addAll(points).color(0xFF22D3EE).width(5));
        LatLngBounds.Builder b = LatLngBounds.builder();
        for (LatLng p : points) b.include(p);
        aMap.moveCamera(CameraUpdateFactory.newLatLngBounds(b.build(), 80));
        return true;
    }

    public void clearTrack() {
        if (track != null) track.remove();
        track = null;
    }

    public boolean trackShown() {
        return track != null;
    }

    public void upload(Uploader u) {
        if (pts.size() < 2) return;
        List<double[]> out = new ArrayList<>();
        for (LatLng p : pts) out.add(new double[]{p.latitude, p.longitude});
        u.upload(out);
    }

    public void setFollow(boolean f) {
        follow = f;
    }

    public boolean centerOnCar() {
        if (carMarker == null) return false;
        aMap.moveCamera(CameraUpdateFactory.newLatLngZoom(carMarker.getPosition(), 18));
        return true;
    }

    /** 定位手机当前位置（WGS-84 → GCJ-02），蓝色标记 + 居中 */
    public void centerOnPhone(double lat, double lon) {
        double[] g = Coords.wgsToGcj(lat, lon);
        LatLng p = new LatLng(g[0], g[1]);
        if (phoneMarker == null) {
            phoneMarker = aMap.addMarker(new MarkerOptions().position(p)
                    .title("我的位置")
                    .icon(BitmapDescriptorFactory.defaultMarker(BitmapDescriptorFactory.HUE_AZURE))
                    .anchor(0.5f, 1.0f).zIndex(9));
        } else {
            phoneMarker.setPosition(p);
        }
        aMap.moveCamera(CameraUpdateFactory.newLatLngZoom(p, 18));
    }

    public boolean follow() {
        return follow;
    }

    public void onTelemetry(double lat, double lon, double headingDeg) {
        if (lat == 0 && lon == 0) return;
        double[] g = Coords.wgsToGcj(lat, lon);
        LatLng p = new LatLng(g[0], g[1]);
        if (carMarker == null) {
            carMarker = aMap.addMarker(new MarkerOptions()
                    .position(p).icon(carIcon).anchor(0.5f, 0.5f).zIndex(10));
        } else {
            carMarker.setPosition(p);
        }
        carMarker.setRotateAngle((float) headingDeg);
        if (firstFix) {
            firstFix = false;
            aMap.moveCamera(CameraUpdateFactory.newLatLngZoom(p, 18));
        } else if (follow) {
            aMap.moveCamera(CameraUpdateFactory.changeLatLng(p));
        }
    }

    public void onResume() {
        mv.onResume();
    }

    public void onPause() {
        mv.onPause();
    }

    public void onDestroy() {
        mv.onDestroy();
    }

    public void onSaveInstanceState(Bundle b) {
        mv.onSaveInstanceState(b);
    }
}