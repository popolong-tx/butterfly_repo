package com.butterfly.flyctrl;

import android.content.ContentProvider;
import android.content.ContentValues;
import android.database.Cursor;
import android.database.MatrixCursor;
import android.net.Uri;
import android.os.ParcelFileDescriptor;
import android.util.Xml;

import org.xmlpull.v1.XmlPullParser;

import java.io.File;
import java.io.FileInputStream;
import java.io.FileNotFoundException;
import java.util.ArrayList;
import java.util.List;

/**
 * 零第三方依赖的 FileProvider 等价实现。
 * 路径白名单来自 res/xml/file_paths.xml（android.support.FILE_PROVIDER_PATHS 约定），
 * 只允许分享白名单目录内的文件，防目录穿越。
 */
public class CsvFileProvider extends ContentProvider {

    public static final String AUTHORITY = "com.butterfly.flyctrl.fileprovider";

    private final List<String> rootNames = new ArrayList<String>();
    private final List<File> rootDirs = new ArrayList<File>();

    @Override
    public boolean onCreate() {
        if (getContext() == null) return false;
        try {
            XmlPullParser p = getContext().getResources().getXml(R.xml.file_paths);
            int event;
            while ((event = p.next()) != XmlPullParser.END_DOCUMENT) {
                if (event != XmlPullParser.START_TAG) continue;
                String tag = p.getName();
                String name = p.getAttributeValue(null, "name");
                String path = p.getAttributeValue(null, "path");
                if (name == null || path == null) continue;
                File base;
                if ("external-files-path".equals(tag)) {
                    base = getContext().getExternalFilesDir(null);
                } else if ("files-path".equals(tag)) {
                    base = getContext().getFilesDir();
                } else if ("cache-path".equals(tag)) {
                    base = getContext().getCacheDir();
                } else if ("external-cache-path".equals(tag)) {
                    base = getContext().getExternalCacheDir();
                } else {
                    continue;
                }
                if (base == null) continue;
                File dir = ".".equals(path) ? base : new File(base, path);
                rootNames.add(name);
                rootDirs.add(dir);
            }
        } catch (Exception e) {
            // 解析失败：退化为只允许 external files 根目录
            File ext = getContext().getExternalFilesDir(null);
            if (ext != null) {
                rootNames.add("external_files");
                rootDirs.add(ext);
            }
        }
        return true;
    }

    /** 把 content://authority/name/sub/... 解析成真实文件，并校验在白名单内。 */
    private File resolve(Uri uri) throws FileNotFoundException {
        if (uri == null) throw new FileNotFoundException("null uri");
        String path = uri.getPath();
        if (path == null || path.length() < 2) throw new FileNotFoundException("bad path");
        String rel = path.substring(1); // 去掉开头 '/'
        int slash = rel.indexOf('/');
        String name = slash < 0 ? rel : rel.substring(0, slash);
        String sub = slash < 0 ? "" : rel.substring(slash + 1);
        int idx = rootNames.indexOf(name);
        if (idx < 0) throw new FileNotFoundException("unknown root " + name);
        File base = rootDirs.get(idx);
        File f = sub.isEmpty() ? base : new File(base, sub);
        try {
            String basePath = base.getCanonicalPath();
            String filePath = f.getCanonicalPath();
            if (!filePath.equals(basePath) && !filePath.startsWith(basePath + File.separator)) {
                throw new FileNotFoundException("path traversal blocked");
            }
        } catch (FileNotFoundException e) {
            throw e;
        } catch (Exception e) {
            throw new FileNotFoundException("cannot resolve: " + e);
        }
        return f;
    }

    @Override
    public Cursor query(Uri uri, String[] projection, String selection,
                        String[] selectionArgs, String sortOrder) {
        MatrixCursor c = new MatrixCursor(new String[]{"_display_name", "_size"});
        try {
            File f = resolve(uri);
            c.addRow(new Object[]{f.getName(), f.length()});
        } catch (FileNotFoundException e) {
            // 返回空 cursor
        }
        return c;
    }

    @Override
    public String getType(Uri uri) {
        return "text/csv";
    }

    @Override
    public ParcelFileDescriptor openFile(Uri uri, String mode) throws FileNotFoundException {
        File f = resolve(uri);
        if (!f.isFile()) throw new FileNotFoundException("not a file: " + f);
        int m = ParcelFileDescriptor.MODE_READ_ONLY;
        if ("w".equals(mode) || "rwt".equals(mode)) m = ParcelFileDescriptor.MODE_READ_WRITE;
        return ParcelFileDescriptor.open(f, m);
    }

    @Override
    public int delete(Uri uri, String selection, String[] selectionArgs) {
        try {
            File f = resolve(uri);
            return f.delete() ? 1 : 0;
        } catch (FileNotFoundException e) {
            return 0;
        }
    }

    @Override
    public Uri insert(Uri uri, ContentValues values) {
        throw new UnsupportedOperationException("read-only provider");
    }

    @Override
    public int update(Uri uri, ContentValues values, String selection, String[] selectionArgs) {
        throw new UnsupportedOperationException("read-only provider");
    }

    /** 供其它组件把本地文件转成 content:// URI（logs/ 等 external files 子目录）。 */
    public static Uri uriFor(android.content.Context ctx, File f) {
        String abs = f.getAbsolutePath().replace('\\', '/');
        File ext = ctx.getExternalFilesDir(null);
        if (ext != null) {
            String base = ext.getAbsolutePath().replace('\\', '/');
            if (abs.startsWith(base)) {
                return Uri.parse("content://" + AUTHORITY + "/external_files" + abs.substring(base.length()));
            }
        }
        File ints = ctx.getFilesDir();
        if (ints != null) {
            String base = ints.getAbsolutePath().replace('\\', '/');
            if (abs.startsWith(base)) {
                return Uri.parse("content://" + AUTHORITY + "/internal_files" + abs.substring(base.length()));
            }
        }
        return Uri.parse("content://" + AUTHORITY + "/external_files/" + f.getName());
    }
}
