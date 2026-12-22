package com.robotapp.uav.ui;

import android.view.LayoutInflater;
import android.view.View;
import android.view.ViewGroup;
import android.widget.TextView;

import androidx.annotation.NonNull;
import androidx.recyclerview.widget.RecyclerView;

import com.robotapp.uav.R;
import com.robotapp.uav.model.TaskItem;

import java.util.ArrayList;
import java.util.List;

public class TaskAdapter extends RecyclerView.Adapter<TaskAdapter.VH> {

    public interface OnTaskClickListener {
        void onTaskClick(TaskItem task);
    }

    private final List<TaskItem> items = new ArrayList<>();
    private String selectedId;
    private OnTaskClickListener listener;

    public void setOnTaskClickListener(OnTaskClickListener l) {
        this.listener = l;
    }

    public void submit(List<TaskItem> data) {
        items.clear();
        if (data != null) items.addAll(data);
        notifyDataSetChanged();
    }

    public void setSelectedId(String id) {
        selectedId = id;
        notifyDataSetChanged();
    }

    public TaskItem selected() {
        for (TaskItem t : items) {
            if (t.id.equals(selectedId)) return t;
        }
        return null;
    }

    @NonNull
    @Override
    public VH onCreateViewHolder(@NonNull ViewGroup parent, int viewType) {
        View v = LayoutInflater.from(parent.getContext()).inflate(R.layout.item_task, parent, false);
        return new VH(v);
    }

    @Override
    public void onBindViewHolder(@NonNull VH holder, int position) {
        TaskItem t = items.get(position);
        holder.name.setText(t.name);
        holder.status.setText(t.status);
        applyBadge(holder.status, t.status);
        holder.meta.setText(t.area + " · " + t.device + " · "
                + t.donePoints() + "/" + t.totalPoints() + " 点");
        holder.itemView.setActivated(t.id.equals(selectedId));
        holder.itemView.setOnClickListener(v -> {
            selectedId = t.id;
            notifyDataSetChanged();
            if (listener != null) listener.onTaskClick(t);
        });
    }

    private void applyBadge(TextView tv, String status) {
        int bg = R.drawable.bg_badge_gray;
        int color = 0xFF475467;
        if ("执行中".equals(status)) {
            bg = R.drawable.bg_badge_blue;
            color = 0xFF1668DC;
        } else if ("已完成".equals(status)) {
            bg = R.drawable.bg_badge_green;
            color = 0xFF067647;
        } else if ("异常".equals(status)) {
            bg = R.drawable.bg_badge_red;
            color = 0xFFB42318;
        } else if ("待执行".equals(status)) {
            bg = R.drawable.bg_badge_orange;
            color = 0xFFB54708;
        }
        tv.setBackgroundResource(bg);
        tv.setTextColor(color);
    }

    @Override
    public int getItemCount() {
        return items.size();
    }

    static class VH extends RecyclerView.ViewHolder {
        final TextView name;
        final TextView status;
        final TextView meta;

        VH(@NonNull View itemView) {
            super(itemView);
            name = itemView.findViewById(R.id.task_name);
            status = itemView.findViewById(R.id.task_status);
            meta = itemView.findViewById(R.id.task_meta);
        }
    }
}
