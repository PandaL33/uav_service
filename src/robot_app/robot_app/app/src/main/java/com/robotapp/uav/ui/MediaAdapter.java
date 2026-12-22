package com.robotapp.uav.ui;

import android.view.LayoutInflater;
import android.view.View;
import android.view.ViewGroup;
import android.widget.TextView;

import androidx.annotation.NonNull;
import androidx.recyclerview.widget.RecyclerView;

import com.robotapp.uav.R;
import com.robotapp.uav.model.PointCloud;

import java.util.ArrayList;
import java.util.List;

public class MediaAdapter extends RecyclerView.Adapter<MediaAdapter.VH> {

    public interface OnMediaClickListener {
        void onMediaClick(PointCloud cloud);
    }

    private final List<PointCloud> items = new ArrayList<>();
    private String selectedId;
    private OnMediaClickListener listener;

    public void setOnMediaClickListener(OnMediaClickListener l) {
        listener = l;
    }

    public void submit(List<PointCloud> data) {
        items.clear();
        if (data != null) items.addAll(data);
        notifyDataSetChanged();
    }

    public void setSelectedId(String id) {
        selectedId = id;
        notifyDataSetChanged();
    }

    public PointCloud selected() {
        for (PointCloud c : items) {
            if (c.id.equals(selectedId)) return c;
        }
        return null;
    }

    public List<PointCloud> items() {
        return items;
    }

    @NonNull
    @Override
    public VH onCreateViewHolder(@NonNull ViewGroup parent, int viewType) {
        View v = LayoutInflater.from(parent.getContext()).inflate(R.layout.item_media, parent, false);
        return new VH(v);
    }

    @Override
    public void onBindViewHolder(@NonNull VH holder, int position) {
        PointCloud c = items.get(position);
        // 标题显示点云文件名（point_cloud_<时间戳>.pcd），副行显示采集日期时间
        holder.type.setText(c.fileName());
        holder.line1.setText(c.date + " " + c.time);
        holder.line2.setText(c.size + " · " + c.status);

        boolean bad = c.isExpired() || PointCloud.STATUS_FAILED.equals(c.status);
        holder.error.setVisibility(bad ? View.VISIBLE : View.GONE);
        if (bad) {
            holder.error.setText(c.isExpired() ? "已失效" : c.failureReason);
        }
        holder.line2.setTextColor(c.isExpired() ? 0xFF98A2B3 : 0xFF475467);
        holder.itemView.setSelected(c.id.equals(selectedId));
        holder.itemView.setOnClickListener(v -> {
            selectedId = c.id;
            notifyDataSetChanged();
            if (listener != null) listener.onMediaClick(c);
        });
    }

    @Override
    public int getItemCount() {
        return items.size();
    }

    static class VH extends RecyclerView.ViewHolder {
        final TextView type;
        final TextView line1;
        final TextView line2;
        final TextView error;

        VH(@NonNull View itemView) {
            super(itemView);
            type = itemView.findViewById(R.id.media_type);
            line1 = itemView.findViewById(R.id.media_line1);
            line2 = itemView.findViewById(R.id.media_line2);
            error = itemView.findViewById(R.id.media_error);
        }
    }
}
