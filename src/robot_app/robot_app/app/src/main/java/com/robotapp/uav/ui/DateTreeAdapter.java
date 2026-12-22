package com.robotapp.uav.ui;

import android.view.LayoutInflater;
import android.view.View;
import android.view.ViewGroup;
import android.widget.TextView;

import androidx.annotation.NonNull;
import androidx.recyclerview.widget.RecyclerView;

import com.robotapp.uav.R;
import com.robotapp.uav.model.CloudTree;

import java.util.ArrayList;
import java.util.List;

/**
 * 采集数据左侧的「月 / 日」目录树（数据来自机载 CLOUDS:DAYS 扫描 data/pcd 目录）。
 */
public class DateTreeAdapter extends RecyclerView.Adapter<DateTreeAdapter.VH> {

    public interface OnDateSelectedListener {
        void onDateSelected(String date); // null 表示全部
    }

    private static class Row {
        String label;
        String date;   // null 表示月份行或全部行
        int level;
        boolean all;   // 「全部数据」行
    }

    private final List<Row> rows = new ArrayList<>();
    private String selectedDate;
    private OnDateSelectedListener listener;

    public void setOnDateSelectedListener(OnDateSelectedListener l) {
        listener = l;
    }

    /** 用机载目录树重建「全部数据 / 月 / 日」三级结构。 */
    public void submit(CloudTree tree, String selectedDate) {
        this.selectedDate = selectedDate;
        rows.clear();

        Row all = new Row();
        all.label = "全部数据" + (tree != null && tree.total > 0 ? " · " + tree.total : "");
        all.level = 0;
        all.all = true;
        rows.add(all);

        if (tree == null) {
            notifyDataSetChanged();
            return;
        }
        for (CloudTree.Month m : tree.months) {
            Row mr = new Row();
            mr.label = monthLabel(m.month) + " · " + m.count;
            mr.level = 0;
            rows.add(mr);

            for (CloudTree.Day d : m.days) {
                Row dr = new Row();
                dr.label = dayLabel(d.date) + " · " + d.count;
                dr.date = d.date;
                dr.level = 1;
                rows.add(dr);
            }
        }
        notifyDataSetChanged();
    }

    private String monthLabel(String key) {
        if (key == null || key.length() < 7) return key == null ? "" : key;
        return key.substring(0, 4) + "年" + Integer.parseInt(key.substring(5, 7)) + "月";
    }

    private String dayLabel(String date) {
        if (date == null || date.length() < 10) return date == null ? "" : date;
        return Integer.parseInt(date.substring(5, 7)) + "月"
                + Integer.parseInt(date.substring(8, 10)) + "日";
    }

    @NonNull
    @Override
    public VH onCreateViewHolder(@NonNull ViewGroup parent, int viewType) {
        View v = LayoutInflater.from(parent.getContext()).inflate(R.layout.item_date, parent, false);
        return new VH(v);
    }

    @Override
    public void onBindViewHolder(@NonNull VH holder, int position) {
        Row r = rows.get(position);
        TextView tv = (TextView) holder.itemView;
        tv.setText(r.label);
        int base = (int) (12 * tv.getResources().getDisplayMetrics().density);
        int indent = (int) (r.level * 21 * tv.getResources().getDisplayMetrics().density);
        tv.setPadding(base + indent, tv.getPaddingTop(), tv.getPaddingEnd(), tv.getPaddingBottom());
        tv.setTypeface(null, r.date != null ? android.graphics.Typeface.NORMAL : android.graphics.Typeface.BOLD);
        tv.setTextColor(r.date != null ? 0xFF667085 : 0xFF344054);
        boolean selected = (r.all && selectedDate == null)
                || (r.date != null && r.date.equals(selectedDate));
        tv.setSelected(selected);
        tv.setOnClickListener(r.all || r.date != null ? v -> {
            selectedDate = r.date;
            notifyDataSetChanged();
            if (listener != null) listener.onDateSelected(r.date);
        } : null);
    }

    @Override
    public int getItemCount() {
        return rows.size();
    }

    static class VH extends RecyclerView.ViewHolder {
        VH(@NonNull View itemView) {
            super(itemView);
        }
    }
}
