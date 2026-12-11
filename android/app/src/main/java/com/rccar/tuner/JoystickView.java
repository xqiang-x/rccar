package com.rccar.tuner;

import android.content.Context;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.util.AttributeSet;
import android.view.MotionEvent;
import android.view.View;

/** 虚拟摇杆：横轴转向、纵轴油门（上推为正），松手回中。 */
public class JoystickView extends View {
    public interface OnMove {
        void onMove(float steer, float throttle);
    }

    private final Paint paint = new Paint(Paint.ANTI_ALIAS_FLAG);
    private float knobX, knobY;
    private OnMove listener;
    private boolean touching;
    private boolean springBack = true;

    public JoystickView(Context c, AttributeSet a) {
        super(c, a);
    }

    public void setOnMove(OnMove l) {
        listener = l;
    }

    /** false = 松手保持位置（云台用），true = 松手回中（油门用） */
    public void setSpringBack(boolean b) {
        springBack = b;
    }

    public void reset() {
        knobX = knobY = 0;
        invalidate();
    }

    @Override
    protected void onDraw(Canvas canvas) {
        float cx = getWidth() / 2f, cy = getHeight() / 2f;
        float r = Math.min(cx, cy) - 8;
        paint.setStyle(Paint.Style.STROKE);
        paint.setStrokeWidth(4);
        paint.setColor(Color.parseColor("#263449"));
        canvas.drawCircle(cx, cy, r, paint);
        // 十字参考线
        paint.setStrokeWidth(2);
        paint.setColor(Color.parseColor("#223049"));
        canvas.drawLine(cx - r, cy, cx + r, cy, paint);
        canvas.drawLine(cx, cy - r, cx, cy + r, paint);
        paint.setStyle(Paint.Style.FILL);
        paint.setColor(touching ? Color.parseColor("#34D399") : Color.parseColor("#111A2B"));
        canvas.drawCircle(cx + knobX * r, cy - knobY * r, r * 0.35f, paint);
        paint.setStyle(Paint.Style.STROKE);
        paint.setStrokeWidth(3);
        paint.setColor(Color.parseColor("#34D399"));
        canvas.drawCircle(cx + knobX * r, cy - knobY * r, r * 0.35f, paint);
    }

    @Override
    public boolean onTouchEvent(MotionEvent e) {
        float cx = getWidth() / 2f, cy = getHeight() / 2f;
        float r = Math.min(cx, cy) - 8;
        switch (e.getActionMasked()) {
            case MotionEvent.ACTION_DOWN:
            case MotionEvent.ACTION_MOVE:
                touching = true;
                float dx = (e.getX() - cx) / r;
                float dy = (cy - e.getY()) / r;
                float m = (float) Math.hypot(dx, dy);
                if (m > 1) {
                    dx /= m;
                    dy /= m;
                }
                knobX = dx;
                knobY = dy;
                if (listener != null) listener.onMove(dx, dy);
                invalidate();
                return true;
            case MotionEvent.ACTION_UP:
            case MotionEvent.ACTION_CANCEL:
                touching = false;
                if (springBack) {
                    knobX = knobY = 0;
                    if (listener != null) listener.onMove(0, 0);
                }
                invalidate();
                return true;
        }
        return super.onTouchEvent(e);
    }
}