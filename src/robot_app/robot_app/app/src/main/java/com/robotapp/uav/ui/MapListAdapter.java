package com.robotapp.uav.ui;

import android.view.LayoutInflater;
import android.view.View;
import android.view.ViewGroup;
import android.widget.TextView;

import androidx.annotation.NonNull;
import androidx.recyclerview.widget.RecyclerView;

import com.robotapp.uav.R;
import com.robotapp.uav.model.MapItem;

import java.util.ArrayList;
import java.util.List;

/** 地图管理页列表适配器（地图名称/创建时间/大小）。 */
public class MapListAdapter extends RecyclerView.Adapter<MapListAdapter.VH> {

    public interface OnMapClickListener {
        void onMapClick(MapItem map);
    }

    private final List<MapItem> items = new ArrayList<>();
    private String selectedId;
    private OnMapClickListener listener;

    public void setOnMapClickListener(OnMapClickListener l) {
        listener = l;
    }

    public void submit(List<MapItem> data) {
        items.clear();
        if (data != null) items.addAll(data);
        notifyDataSetChanged();
    }

    public void setSelectedId(String md5) {
        selectedId = md5;
        notifyDataSetChanged();
    }

    @NonNull
    @Override
    public VH onCreateViewHolder(@NonNull ViewGroup parent, int viewType) {
        View v = LayoutInflater.from(parent.getContext())
                .inflate(R.layout.item_map, parent, false);
        return new VH(v);
    }

    @Override
    public void onBindViewHolder(@NonNull VH holder, int position) {
        MapItem m = items.get(position);
        holder.name.setText(m.name);
        holder.line1.setText(m.created);
        String size = "点云 " + MapListAdapter.humanSize(m.pcdSize);
        if (m.jpgSize > 0) {
            size += " · 栅格图 " + MapListAdapter.humanSize(m.jpgSize);
        } else {
            size += " · 无栅格图";
        }
        holder.line2.setText(size);
        holder.itemView.setSelected(m.md5.equals(selectedId));
        holder.itemView.setOnClickListener(v -> {
            selectedId = m.md5;
            notifyDataSetChanged();
            if (listener != null) listener.onMapClick(m);
        });
    }

    @Override
    public int getItemCount() {
        return items.size();
    }

    public static String humanSize(long bytes) {
        if (bytes <= 0) return "0B";
        if (bytes < 1024) return bytes + "B";
        if (bytes < 1024 * 1024) return String.format(java.util.Locale.US, "%.1fKB", bytes / 1024f);
        if (bytes < 1024L * 1024 * 1024) {
            return String.format(java.util.Locale.US, "%.1fMB", bytes / 1024f / 1024f);
        }
        return String.format(java.util.Locale.US, "%.2fGB", bytes / 1024f / 1024f / 1024f);
    }

    static class VH extends RecyclerView.ViewHolder {
        final TextView name;
        final TextView line1;
        final TextView line2;

        VH(@NonNull View itemView) {
            super(itemView);
            name = itemView.findViewById(R.id.map_name);
            line1 = itemView.findViewById(R.id.map_line1);
            line2 = itemView.findViewById(R.id.map_line2);
        }
    }
}
