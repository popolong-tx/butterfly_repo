package com.butterfly.flyctrl;

import android.app.Activity;
import android.app.AlertDialog;
import android.content.DialogInterface;
import android.content.Intent;
import android.net.Uri;
import android.os.Bundle;
import android.view.View;
import android.widget.AdapterView;
import android.widget.ArrayAdapter;
import android.widget.Button;
import android.widget.ListView;
import android.widget.TextView;

import java.io.File;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Date;
import java.util.Locale;

/** 飞行记录列表：点击 = 系统分享 / 删除。 */
public class LogListActivity extends Activity {

    private ListView list;
    private TextView tvEmpty;
    private File[] files = new File[0];
    private final SimpleDateFormat dateFmt = new SimpleDateFormat("MM-dd HH:mm:ss", Locale.US);

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        setContentView(R.layout.activity_log_list);
        list = (ListView) findViewById(R.id.list);
        tvEmpty = (TextView) findViewById(R.id.tvEmpty);
        Button btnRefresh = (Button) findViewById(R.id.btnRefresh);
        btnRefresh.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { refresh(); }
        });
        list.setOnItemClickListener(new AdapterView.OnItemClickListener() {
            @Override public void onItemClick(AdapterView<?> parent, View view, int position, long id) {
                if (position < files.length) showOptions(files[position]);
            }
        });
    }

    @Override
    protected void onResume() {
        super.onResume();
        refresh();
    }

    private File logsDir() {
        android.content.Context ext = this;
        File base = getExternalFilesDir(null);
        return base != null ? new File(base, "logs") : new File(getFilesDir(), "logs");
    }

    private void refresh() {
        File dir = logsDir();
        File[] fs = dir.listFiles();
        ArrayList<File> csvs = new ArrayList<File>();
        if (fs != null) {
            for (File f : fs) {
                if (f.isFile() && f.getName().toLowerCase(Locale.US).endsWith(".csv")) {
                    csvs.add(f);
                }
            }
        }
        files = csvs.toArray(new File[0]);
        Arrays.sort(files, new java.util.Comparator<File>() {
            @Override public int compare(File a, File b) {
                return Long.compare(b.lastModified(), a.lastModified());
            }
        });

        ArrayList<String> labels = new ArrayList<String>();
        for (File f : files) {
            labels.add(f.getName() + "\n"
                    + (f.length() / 1024.0) + " KB · " + dateFmt.format(new Date(f.lastModified())));
        }
        list.setAdapter(new ArrayAdapter<String>(this,
                android.R.layout.simple_list_item_1, labels));
        tvEmpty.setVisibility(files.length == 0 ? View.VISIBLE : View.GONE);
    }

    private void showOptions(final File f) {
        new AlertDialog.Builder(this)
                .setTitle(f.getName())
                .setItems(new String[]{"分享", "删除"}, new DialogInterface.OnClickListener() {
                    @Override public void onClick(DialogInterface dialog, int which) {
                        if (which == 0) share(f);
                        else confirmDelete(f);
                    }
                })
                .setNegativeButton("取消", null)
                .show();
    }

    private void share(File f) {
        try {
            Uri uri = CsvFileProvider.uriFor(this, f);
            Intent i = new Intent(Intent.ACTION_SEND);
            i.setType("text/csv");
            i.putExtra(Intent.EXTRA_STREAM, uri);
            i.putExtra(Intent.EXTRA_SUBJECT, f.getName());
            i.addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION);
            startActivity(Intent.createChooser(i, "分享 " + f.getName()));
        } catch (Exception e) {
            new AlertDialog.Builder(this)
                    .setMessage("分享失败: " + e.getMessage())
                    .setPositiveButton("确定", null)
                    .show();
        }
    }

    private void confirmDelete(final File f) {
        new AlertDialog.Builder(this)
                .setMessage("删除 " + f.getName() + "？")
                .setPositiveButton("删除", new DialogInterface.OnClickListener() {
                    @Override public void onClick(DialogInterface dialog, int which) {
                        f.delete();
                        refresh();
                    }
                })
                .setNegativeButton("取消", null)
                .show();
    }
}
