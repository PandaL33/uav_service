package com.robotapp.uav;

import android.app.AlertDialog;
import android.content.Context;
import android.content.SharedPreferences;
import android.content.res.Configuration;
import android.database.Cursor;
import android.graphics.BitmapFactory;
import android.graphics.Color;
import android.media.AudioManager;
import android.media.ToneGenerator;
import android.net.Uri;
import android.net.wifi.WifiManager;
import android.os.SystemClock;
import android.provider.OpenableColumns;
import android.os.Bundle;
import android.text.InputType;
import android.view.Gravity;
import android.widget.SeekBar;
import android.os.Handler;
import android.os.Looper;

import android.util.DisplayMetrics;
import android.util.TypedValue;
import android.view.View;
import android.view.MotionEvent;
import android.view.ViewGroup;
import android.view.ViewParent;
import android.view.Window;
import android.view.WindowManager;
import android.widget.EditText;
import android.widget.FrameLayout;
import android.widget.ImageView;
import android.widget.LinearLayout;
import android.widget.ProgressBar;
import android.widget.TextView;

import androidx.activity.OnBackPressedCallback;
import androidx.activity.result.ActivityResultLauncher;
import androidx.activity.result.contract.ActivityResultContracts;
import androidx.appcompat.app.AppCompatActivity;
import androidx.media3.ui.PlayerView;
import androidx.recyclerview.widget.GridLayoutManager;
import androidx.recyclerview.widget.LinearLayoutManager;
import androidx.recyclerview.widget.RecyclerView;

import com.robotapp.uav.model.CloudTree;
import com.robotapp.uav.model.MapItem;
import com.robotapp.uav.model.PointCloud;
import com.robotapp.uav.model.TaskItem;
import com.robotapp.uav.model.Telemetry;
import com.robotapp.uav.ros2.Ros2Manager;
import com.robotapp.uav.ros2.UavRos2Client;
import com.robotapp.uav.ui.DateTreeAdapter;
import com.robotapp.uav.ui.FlyMapView;
import com.robotapp.uav.ui.PointCloudView;
import com.robotapp.uav.ui.PointCloudMapView;
import com.robotapp.uav.ui.MediaAdapter;
import com.robotapp.uav.ui.MapListAdapter;
import com.robotapp.uav.ui.TaskAdapter;
import com.robotapp.uav.ui.VideoPlaceholderView;
import com.robotapp.uav.ui.ZClipPanel;
import com.robotapp.uav.util.DataStore;
import com.robotapp.uav.video.RtspPlayer;

import org.json.JSONArray;
import org.json.JSONObject;
import org.json.JSONTokener;

import java.io.BufferedInputStream;
import java.io.BufferedOutputStream;
import java.io.ByteArrayOutputStream;
import java.io.DataInputStream;
import java.io.DataOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.nio.charset.StandardCharsets;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;

/**
 * 遥控器主界面：画面/地图操控台、任务管理、采集数据管理。
 */
public class MainActivity extends AppCompatActivity implements UavRos2Client.Listener {

    /** UI 设计基准：960×540dp（MK15 density 320，1dp=2px），布局与字号数值即设计稿坐标。 */
    @Override
    protected void attachBaseContext(Context newBase) {
        Configuration config = new Configuration(newBase.getResources().getConfiguration());
        DisplayMetrics metrics = newBase.getResources().getDisplayMetrics();
        // 固定 density 为 320：1920×1080 屏幕即 960×540dp 设计坐标
        config.densityDpi = DisplayMetrics.DENSITY_XHIGH;
        config.fontScale = 1f;
        config.screenWidthDp = (int) (metrics.widthPixels * 160f / config.densityDpi);
        config.screenHeightDp = (int) (metrics.heightPixels * 160f / config.densityDpi);
        config.smallestScreenWidthDp = Math.min(config.screenWidthDp, config.screenHeightDp);
        super.attachBaseContext(newBase.createConfigurationContext(config));
    }

    private static final int PAGE_CONSOLE = 0;
    private static final int PAGE_TASKS = 1;
    private static final int PAGE_MEDIA = 2;
    private static final int PAGE_MAPS = 3;

    private static final int VIEW_CAM = 0;
    private static final int VIEW_MAP = 1;
    private static final int VIEW_LIVE = 2;

    private static final int TAB_MAP = 0;
    private static final int TAB_LIVE = 1;
    private static final int TAB_CLOUD = 2;
    private static final int TAB_LOG = 3;

    private final Handler ui = new Handler(Looper.getMainLooper());
    private final DataStore store = DataStore.get();
    /* ---------------- SuperLIO 漂移全页面警示 ---------------- */
    private LinearLayout locAlertBanner;
    private TextView locAlertReason;
    private boolean locDriftActive;
    /** 用户手动关闭漂移横幅：保持当前告警状态但不再显示/发声，CLEARED 后重置 */
    private boolean locDriftDismissed;
    private ToneGenerator locTone;
    private Runnable locAlarmRunnable;
    private long locAlarmUntilMs;
    private final Map<String, Boolean> serviceRunning = new HashMap<>();
    /** systemd 服务细状态：0 已停止 1 运行中 2 启动中 3 停止中 */
    private final Map<String, Integer> serviceCodes = new HashMap<>();
    private final List<TaskItem> filteredTasks = new ArrayList<>();
    private final List<String> execLog = new ArrayList<>();

    private UavRos2Client ros2;
    /** WiFi 高性能锁：防止息屏后 WiFi 进入省电休眠，导致与机载链路偶发断连 */
    private WifiManager.WifiLock wifiLock;
    private RtspPlayer rtsp;
    private boolean online;
    private boolean rtspPlaying;
    private boolean destroyFlag;

    private int page = PAGE_CONSOLE;
    private int viewMode = VIEW_CAM;
    /** 地图图层选择：0 点云地图 1 卫星影像 */
    private int layerSel;
    /** 默认自动模式（原型：自动高亮） */
    private boolean autoMode = false;
    /** 当前自动模式是否由 App 启动任务触发（任务结束/终止时切回手动） */
    private boolean autoByTask;
    /** 首页遥测数据面板显隐（顶栏电量按钮切换，默认显示并蓝底高亮） */
    private boolean telePanelVisible = true;
    private int wpIndex;
    private boolean navTmpMode;
    private boolean hasTempPoint;
    private float navHeight = 2f;
    private float navYaw = 0f;
    private long lastBackAt;

    private String taskFilter;
    private TaskItem selectedTask;
    private TaskItem execTask;
    /** 任务处于导航服务启动阶段（含等待 systemctl 启动 ego_planner），打开详情也持续显示进度 */
    private boolean execStarting;
    private String execStartingMsg = "";

    private String mediaDateFilter;
    private PointCloud selectedCloud;
    /** 机载 CLOUDS:DAYS 返回的日期树（左树数据源），加载失败时回退本地构建 */
    private CloudTree cloudsTree;
    /** 采集数据机载加载防抖 */
    private long lastCloudsLoadMs;
    /** 采集数据加载失败 toast 限频 */
    private long lastCloudsErrToastMs;

    /* ---------------- 地图管理 ---------------- */
    private TextView btnMaps;
    /** 地图管理页（三栏：建图发起 / 地图列表 / 地图详情），仅任务管理页显示入口 */
    private View pageMaps;
    private EditText etMapName;
    private TextView tvMapStatus;
    private ProgressBar mapStartProgress;
    private TextView tvMapDetail;
    private TextView mapTvSummary;
    private ImageView ivMapImgRef;
    private TextView tvMapImgStateRef;
    private RecyclerView mapList;
    private MapListAdapter mapAdapter;
    private final List<MapItem> mapItems = new ArrayList<>();
    private MapItem selectedMap;
    /** 首页点云地图本地缓存：按地图 MD5 保存点云，供离线/快速显示，随地图管理删除 */
    private static final String MAP_CACHE_DIR = "map_cache";
    private static final String MAP_CACHE_PREF = "map_cache_pref";
    private String homeMapMd5;
    /** 建图指令受理中标志（防重复发起） */
    private boolean mapBuilding;

    /* ---------------- 视图 ---------------- */
    private View pageConsole;
    private View pageTasks;
    private View pageMedia;
    private View execOverlay;
    private View quickOverlay;   // 现场建任务覆盖层（弹出方式与任务执行详情一致）
    private TextView toastView;
    private TextView chipOnline;
    private TextView tvBattery;
    private TextView btnViewCam;
    private TextView btnViewMap;
    private TextView btnViewLive;
    private TextView btnMode;
    private TextView btnTasks;
    private TextView btnMedia;
    private TextView tvMapLayer;
    // 点云地图叠加控制条
    private View mapControls;
    private View topBar;
    private TextView tvMapFull;
    private TextView tvMapView;
    private TextView tvMapAvoidVal;
    private boolean mapFullscreen;
    // 右上统一控制面板（飞行控制/指点飞行/地图选项）
    private View panelRight;
    private View rightHeader;
    private View rightContent;
    private View rightScroll;
    private TextView rightCollapse;
    private TextView rightTitle;
    private View rightTabs;
    private TextView tabPanelFlight, tabPanelNav, tabPanelMap;
    private View rightMapSection;
    private int rightTab = 0;
    // 右上框内容列宽（跟随标题栏实测宽度），0 表示尚未测量
    private int rightColumnWidthPx = 0;
    // 视频左下角地图小窗
    private View panelMini;
    private View panelMini2;
    private FrameLayout mini2Content, mini2VideoBox;
    private TextView mini2TabVideo, mini2TabSat, mini2TabCloud, mini2TabLive;
    private TextView mini2Collapse;
    private View mini2Header, miniHeader;
    private FlyMapView miniFlyMap;
    private PointCloudMapView miniCloudMap;
    private PointCloudView miniLiveCloud;
    private int mini2Type = 0;
    private boolean mini2Collapsed;
    private FrameLayout miniContent;
    private TextView miniTabSat, miniTabCloud, miniTabLive, miniCollapse;
    private int miniType = 0;
    private boolean miniCollapsed;
    private PointCloudView consoleLiveCloud;
    private final Runnable consoleLiveTick = new Runnable() {
        @Override
        public void run() {
            if (destroyFlag) return;
            if (ros2 != null && online && page == PAGE_CONSOLE
                    && (viewMode == VIEW_LIVE
                    || (viewMode == VIEW_CAM && miniType == 2 && !miniCollapsed))) {
                redrawRealtimeClouds();
            }
            ui.postDelayed(this, EXEC_GRID_REFRESH_MS);
        }
    };
    private int mapViewMode;
    private float avoidRadiusM = 0f;
    // 本机累计的实际飞行轨迹（world ENU 米，叠加到点云地图）
    private final java.util.ArrayList<Float> trailXs = new java.util.ArrayList<>();
    private final java.util.ArrayList<Float> trailYs = new java.util.ArrayList<>();
    private final java.util.ArrayList<Float> trailZs = new java.util.ArrayList<>();
    private float lastTrailX = Float.NaN, lastTrailY = Float.NaN;
    private TextView tvAlt;
    private TextView tvDist;
    private TextView tvSpeed;
    private TextView tvHeading;
    private TextView tvCoord;
    /** 遥测面板头部：导航服务（ego_planner）状态与启停切换按钮 */
    private TextView tvTeleNavState;
    private TextView btnTeleNavToggle;
    private boolean teleNavBusy;
    /** 仿真环境标记（服务端上报 sim=1）：导航常驻运行，不提供启停 */
    private boolean simMode;
    private TextView btnTakeoff;
    private TextView tvNavWp;
    /** 已标注航点弹窗（可滑动列表 + 行内删除按钮）见 showWaypointDropdown */
    private int presetWaypointCount;
    private EditText etNavHeight;
    private EditText etNavX;
    private EditText etNavY;
    private EditText etNavYaw;
    private View btnSvcCollect;
    private View btnSvcVideo;
    private View btnSvcLocate;
    private TextView tvSvcCollectState;
    private TextView tvSvcVideoState;
    private TextView tvSvcLocateState;
    private LinearLayoutPanels panels;
    private VideoPlaceholderView videoPlaceholder;
    private PlayerView playerView;
    private FlyMapView flyMap;
    private PointCloudMapView cloudMap;
    private PointCloudMapView execMap;
    /** 执行详情地图正在加载/展示任务关联地图（避免被默认 /robot_app/pcd_map 覆盖） */
    private boolean execMapTaskMapActive;
    /** 现场建任务对话框左侧点云地图（打开时非空，用于转发点云加载进度） */
    private PointCloudMapView quickTaskMap;
    /** 现场建任务已选航点 */
    private final List<TaskItem.Point> quickPicked = new ArrayList<>();
    /** 导入 Web 航点 JSON 的文件选择器（现场建任务覆盖层） */
    private final ActivityResultLauncher<String[]> quickImportLauncher =
            registerForActivityResult(new ActivityResultContracts.OpenDocument(), this::onQuickImportUri);
    /** 现场建任务当前选中（编辑中）的航点下标，-1 = 未选中 */
    private int quickSelected = -1;
    /** 现场建任务列表刷新回调（对话框打开时非空） */
    private Runnable quickRefresh;
    /** 选中航点 X/Y/Z 步进值显示 */
    private TextView quickTvX;
    private TextView quickTvY;
    private TextView quickTvZ;
    private TextView quickTvW;
    private SeekBar quickSeekW;
    /** X/Y/Z 步进面板（仅选中航点时显示） */
    private View quickCoordPanel;
    /** 现场建任务：记录当前位置按钮与定位状态 */
    private TextView quickRecordBtn;
    private TextView quickLocStatus;
    /** 现场建任务：右上 ego_planner 开关与状态 */
    private TextView quickEgoBtn;
    private TextView quickEgoStatus;
    private ProgressBar quickEgoProgress;
    private boolean quickEgoRunning;
    private boolean quickEgoBusy;
    /** 选中航点坐标步进幅度（米） */
    private static final float COORD_STEP_M = 0.1f;
    /** 最近一次收到的 /robot_app/pcd_map 完整点云（与点云页共用数据源） */
    private float[] lastPcdCloud;
    private int lastPcdCount;
    /** 高度（Z）裁剪面板：点云地图 / 执行详情地图 / 已采点云 / 实时点云 */
    private ZClipPanel zclipMap;
    private ZClipPanel zclipExecMap;
    private ZClipPanel zclipExecCloud;
    private ZClipPanel zclipMlive;

    private RecyclerView taskList;
    private TaskAdapter taskAdapter;
    private TextView taskEmpty;
    private View taskCard;
    private TextView detailName;
    private TextView detailStatus;
    private TextView detailInfo;
    private TextView detailPoints;
    private TextView detailHint;
    private TextView btnTaskStart;
    private TextView btnTaskStop;
    private TextView btnTaskDelete;
    // 任务列表静默刷新状态：事件驱动刷新时暂存，待 TASKS:LOAD 返回后应用
    private boolean tasksLoading;
    private boolean tasksReloadPending;
    private String pendingTaskEventId, pendingTaskEventName, pendingTaskEventMsg;
    private int pendingTaskEventProgress;
    private TextView filterAll;
    private TextView filterPending;
    private TextView filterWaitUpload;
    private TextView filterRunning;
    private TextView filterDone;
    private TextView filterError;

    private TextView execTitle;
    private TextView execProgress;
    private TextView execHint;
    private ProgressBar execStartProgress;
    private TextView btnExecPause;
    private TextView btnExecStop;
    private TextView btnExecClose;
    private TextView btnExecTabMap;
    private TextView btnExecTabLog;
    private TextView btnExecExport;

    private ViewGroup execLiveContainer;
    private View execCloudContainer;
    private View execLogContainer;
    private PointCloudView execCloud;
    private TextView execCloudInfo;
    private TextView execLogView;
    private boolean execPaused;
    /** 执行详情「实时画面」：独立 RTSP 拉流（与首页画面一致，切页签启停） */
    private PlayerView execPlayerView;
    private VideoPlaceholderView execVideoPlaceholder;
    private RtspPlayer execRtsp;
    private boolean execRtspPlaying;
    /** 已采点云页签定时刷新：页签可见时周期性 CLOUD:GET 拉取机载累计点云（源自 /grid_map/occupancy_inflate/web_processed） */
    private static final long EXEC_GRID_REFRESH_MS = 5000;
    private boolean execGridTimerOn;
    private final Runnable execGridTick = new Runnable() {
        @Override
        public void run() {
            if (!execGridTimerOn || destroyFlag) return;
            redrawRealtimeClouds();
            ui.postDelayed(this, EXEC_GRID_REFRESH_MS);
        }
    };

    private RecyclerView dateTree;
    private DateTreeAdapter dateTreeAdapter;
    private RecyclerView mediaGrid;
    private MediaAdapter mediaAdapter;
    private TextView mediaStats;
    private TextView mediaExpired;
    private TextView mediaInfo;

    // 点云详情覆盖层（CLOUD:FILE:GET 下发进度与渲染，弹出方式与任务执行详情一致）
    private View cloudOverlay;
    private TextView cloudDetailProgress;
    private ProgressBar cloudDetailBar;
    private PointCloudView cloudDetailView;
    private boolean cloudDetailActive;
    // 地图点云详情覆盖层（MAP:FILE:GET，与采集数据「查看详情」同一交互）
    private View mapCloudOverlay;
    private TextView mapCloudProgress;
    private ProgressBar mapCloudBar;
    private PointCloudView mapCloudView;
    private boolean mapDetailActive;
    // 栅格图放大查看覆盖层与当前位图缓存
    private View mapImgViewer;
    private ImageView mapImgViewerImg;
    private android.graphics.Bitmap mapImgBitmap;
    // 实时点云覆盖层（与任务执行详情「已采点云」同一数据源 /robot_app/grid_pcd）
    private View mapLiveOverlay;
    private PointCloudView mapLiveCloud;
    private TextView mapLiveInfo;
    private float[] lastLiveCloudXyz;
    private int lastLiveCloudCount;
    /** 地图页当前航点航线（归一化坐标/朝角/高度/标签），实时点云页同步叠加 */
    private float[] mapRouteNX, mapRouteNY, mapRouteHeads, mapRouteZs;
    private String[] mapRouteLabels;
    private boolean mapLiveTimerOn;
    private final Runnable mapLiveTick = new Runnable() {
        @Override
        public void run() {
            if (!mapLiveTimerOn || destroyFlag) return;
            redrawRealtimeClouds();
            ui.postDelayed(this, EXEC_GRID_REFRESH_MS);
        }
    };
    // 建图标记航点：直接叠加在实时点云页面，管理按钮从右下角展开/收起
    private View mapWpPanel;
    private TextView mapWpInfo;
    private TextView btnMapMark;
    private TextView btnMapWpManage;
    private boolean mapWpPanelExpanded;
    private final List<TaskItem.Point> mapMarkPicked = new ArrayList<>();
    /** 本轮建图标记是否已自动/手动生成过任务（避免 COMPLETED 重复生成） */
    private boolean mapMarkTaskGenerated;
    /** 由建图标记生成的任务 ID（建图完成默认地图切换后需重新落盘到新地图目录） */
    private String mapMarkTaskId;
    /** 本轮建图的名称（发起建图时记录，用于生成任务命名） */
    private String mapBuildName = "";
    /** 地图管理页「开始建图/停止建图」按钮及建图中状态 */
    private TextView btnMapBuild;
    private boolean mapBuildActive;
    /** 导出航点 JSON：等待用户选择保存位置后写入的内容 */
    private String pendingExportJson;
    private final ActivityResultLauncher<String> exportWaypointsLauncher =
            registerForActivityResult(new ActivityResultContracts.CreateDocument("application/json"),
                    this::onExportWaypointsUri);
    private View mediaActionRow1;
    private TextView tvMediaSummary;

    private final Runnable hideToast = () -> {
        toastView.animate().alpha(0f).setDuration(180).withEndAction(() -> {
            toastView.setVisibility(View.GONE);
        }).start();
    };

    private static class LinearLayoutPanels {
        View tele;
        View flight;
        View nav;
        View service;
    }
    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        RobotConfig.init(getApplicationContext());
        setContentView(R.layout.activity_main);
        // WiFi 高性能锁（WAKE_LOCK 权限已在 Manifest 声明）：
        // 息屏/后台时系统会让 WiFi 芯片进省电休眠，导致 ws://机载:9090 链路
        // 出现「No route to host」级别的长时间断连；持锁后保持链路常活
        WifiManager wm = (WifiManager) getApplicationContext().getSystemService(Context.WIFI_SERVICE);
        if (wm != null) {
            wifiLock = wm.createWifiLock(WifiManager.WIFI_MODE_FULL_HIGH_PERF, "robot-app:wifi");
            wifiLock.setReferenceCounted(false);
            wifiLock.acquire();
        }
        setupWindow();
        setupLocDriftAlert();
        bindViews();
        setupTopBar();
        setupConsole();
        setupTaskPage();
        setupMediaPage();
        setupMapsPage();
        setupAdapters();
        setupBackHandler();

        ros2 = Ros2Manager.init(this);
        ros2.setListener(this);

        serviceRunning.put(RobotConfig.UNIT_COLLECT, true);
        serviceRunning.put(RobotConfig.UNIT_VIDEO, true);
        serviceRunning.put(RobotConfig.UNIT_LOCATE, true);
        serviceCodes.put(RobotConfig.UNIT_COLLECT, 1);
        serviceCodes.put(RobotConfig.UNIT_VIDEO, 1);
        serviceCodes.put(RobotConfig.UNIT_LOCATE, 1);
        refreshServiceButtons();

        refreshFilters();
        refreshTasks();
        refreshMedia();
        selectTask(store.tasks.isEmpty() ? null : store.tasks.get(0));

        switchView(VIEW_CAM);
        showPage(PAGE_CONSOLE);
        restoreHomeMapCache();

        rtsp = new RtspPlayer(playerView);
        rtsp.setUrl(RobotConfig.RTSP_URL);
        rtsp.setListener((playing, message) -> runOnUiThread(() -> {
            rtspPlaying = playing;
            updateVideoLayers();
        }));
        rtsp.setCatchupListener(catching -> runOnUiThread(this::updateVideoLayers));
        rtsp.start();

        // 执行详情「实时画面」独立拉流：切到页签才 start，离开立即 stop
        execRtsp = new RtspPlayer(execPlayerView);
        execRtsp.setUrl(RobotConfig.RTSP_URL);
        execRtsp.setListener((playing, message) -> runOnUiThread(() -> {
            execRtspPlaying = playing;
            syncExecLive();
        }));
        execRtsp.setCatchupListener(catching -> runOnUiThread(this::syncExecLive));

        ros2.start();
        toast(Ros2Manager.isMock() ? "演示模式：USE_MOCK_CLIENT=true，遥测为本地模拟" : "rosbridge 已启动");
    }
    private void setupWindow() {
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        applyImmersive();
    }

    private void applyImmersive() {
        getWindow().getDecorView().setSystemUiVisibility(
                View.SYSTEM_UI_FLAG_LAYOUT_STABLE
                        | View.SYSTEM_UI_FLAG_LAYOUT_HIDE_NAVIGATION
                        | View.SYSTEM_UI_FLAG_LAYOUT_FULLSCREEN
                        | View.SYSTEM_UI_FLAG_HIDE_NAVIGATION
                        | View.SYSTEM_UI_FLAG_FULLSCREEN
                        | View.SYSTEM_UI_FLAG_IMMERSIVE_STICKY);
    }

    @Override
    public void onWindowFocusChanged(boolean hasFocus) {
        super.onWindowFocusChanged(hasFocus);
        if (hasFocus) applyImmersive();
    }

    private void bindViews() {
        toastView = findViewById(R.id.toast);
        pageConsole = findViewById(R.id.page_console);
        pageTasks = findViewById(R.id.page_tasks);
        pageMaps = findViewById(R.id.page_maps);
        pageMedia = findViewById(R.id.page_media);
        execOverlay = findViewById(R.id.exec_overlay);
        quickOverlay = findViewById(R.id.quick_overlay);
        cloudOverlay = findViewById(R.id.cloud_overlay);
        cloudDetailProgress = findViewById(R.id.tv_cd_progress);
        cloudDetailBar = findViewById(R.id.pb_cd);
        cloudDetailView = findViewById(R.id.cd_cloud);

        chipOnline = findViewById(R.id.chip_online);

        // 点击“点击重连”状态芯片：主动重连 ROS2 链路并重启 RTSP 拉流（复用节点，仅重启自旋线程）
        chipOnline.setOnClickListener(v -> {
            if (online) return;
            toast("正在重新连接链路…");
            ros2.reconnect();
            if (rtsp != null && viewMode == VIEW_CAM) {
                rtspPlaying = false;
                rtsp.stop();
                rtsp.start();
            }
        });
        tvBattery = findViewById(R.id.tv_battery);
        btnViewCam = findViewById(R.id.btn_view_cam);
        btnViewMap = findViewById(R.id.btn_view_map);
        btnViewLive = findViewById(R.id.btn_view_live);
        cloudMap = findViewById(R.id.cloud_map);
        consoleLiveCloud = findViewById(R.id.console_live_cloud);
        // 点云地图：绿色三角无人机标记；位置/航向角由遥测回调实时刷新
        //（setDevicePositionMeters，航向 0°朝东约定在视图内换算绘制）
        cloudMap.setDeviceMarkColor(0xFF22C55E);
        btnMode = findViewById(R.id.btn_mode);
        btnTasks = findViewById(R.id.btn_tasks);
        btnMedia = findViewById(R.id.btn_media);
        btnMaps = findViewById(R.id.btn_maps);

        videoPlaceholder = findViewById(R.id.video_placeholder);
        playerView = findViewById(R.id.player_view);
        playerView.setKeepContentOnPlayerReset(true);
        flyMap = findViewById(R.id.fly_map);
        tvMapLayer = findViewById(R.id.tv_map_layer);

        tvAlt = findViewById(R.id.tv_alt);
        tvDist = findViewById(R.id.tv_dist);
        tvSpeed = findViewById(R.id.tv_speed);
        tvHeading = findViewById(R.id.tv_heading);
        tvCoord = findViewById(R.id.tv_coord);
        tvTeleNavState = findViewById(R.id.tv_tele_nav_state);
        btnTeleNavToggle = findViewById(R.id.btn_tele_nav_toggle);
        btnTeleNavToggle.setOnClickListener(v -> toggleTeleNavService());
        btnTakeoff = findViewById(R.id.btn_takeoff);
        tvNavWp = findViewById(R.id.tv_nav_wp);
        etNavHeight = findViewById(R.id.et_nav_height);
        etNavX = findViewById(R.id.et_nav_x);
        etNavY = findViewById(R.id.et_nav_y);
        etNavYaw = findViewById(R.id.et_nav_yaw);

        btnSvcCollect = findViewById(R.id.btn_svc_collect);
        btnSvcVideo = findViewById(R.id.btn_svc_video);
        btnSvcLocate = findViewById(R.id.btn_svc_locate);
        tvSvcCollectState = findViewById(R.id.tv_svc_collect_state);
        tvSvcVideoState = findViewById(R.id.tv_svc_video_state);
        tvSvcLocateState = findViewById(R.id.tv_svc_locate_state);

        panels = new LinearLayoutPanels();
        panels.tele = findViewById(R.id.panel_tele);
        panels.flight = findViewById(R.id.panel_flight);
        panels.nav = findViewById(R.id.panel_nav);
        panels.service = findViewById(R.id.panel_service);

        taskList = findViewById(R.id.task_list);
        taskEmpty = findViewById(R.id.task_empty);
        taskCard = findViewById(R.id.task_card);
        detailName = findViewById(R.id.detail_task_name);
        detailStatus = findViewById(R.id.detail_task_status);
        detailInfo = findViewById(R.id.detail_task_info);
        detailPoints = findViewById(R.id.detail_task_points);
        detailHint = findViewById(R.id.detail_task_hint);
        btnTaskStart = findViewById(R.id.btn_task_start);
        btnTaskStop = findViewById(R.id.btn_task_stop);
        btnTaskDelete = findViewById(R.id.btn_task_delete);
        filterAll = findViewById(R.id.filter_all);
        filterPending = findViewById(R.id.filter_pending);
        filterWaitUpload = findViewById(R.id.filter_wait_upload);
        filterRunning = findViewById(R.id.filter_running);
        filterDone = findViewById(R.id.filter_done);
        filterError = findViewById(R.id.filter_error);

        execTitle = findViewById(R.id.tv_exec_title);
        execProgress = findViewById(R.id.tv_exec_progress);
        execHint = findViewById(R.id.tv_exec_hint);
        execStartProgress = findViewById(R.id.pb_exec_start);
        btnExecPause = findViewById(R.id.btn_exec_pause);
        btnExecStop = findViewById(R.id.btn_exec_stop);
        btnExecClose = findViewById(R.id.btn_exec_close);
        btnExecTabMap = findViewById(R.id.btn_exec_tab_map);
        btnExecTabLog = findViewById(R.id.btn_exec_tab_log);
        btnExecExport = findViewById(R.id.btn_exec_export);

        execMap = findViewById(R.id.exec_map);
        // 作业地图显示 (0,0,0) 停机坪标注（白色圆点 + 文字）
        execMap.setPadMarker(true);
        // 任务视图信息文字移到左下角，与右下角高度裁剪面板同处底部
        execMap.setHudBottom(true);
        execLiveContainer = findViewById(R.id.exec_live_container);
        execCloudContainer = findViewById(R.id.exec_cloud_container);
        execLogContainer = findViewById(R.id.exec_log_container);
        execCloud = findViewById(R.id.exec_cloud);
        execCloudInfo = findViewById(R.id.tv_exec_cloud_info);
        execLogView = findViewById(R.id.tv_exec_log);
        execPlayerView = findViewById(R.id.exec_player_view);
        execPlayerView.setKeepContentOnPlayerReset(true);
        if (execLiveContainer.getChildCount() > 0
                && execLiveContainer.getChildAt(0) instanceof VideoPlaceholderView) {
            execVideoPlaceholder = (VideoPlaceholderView) execLiveContainer.getChildAt(0);
        }

        dateTree = findViewById(R.id.date_tree);
        mediaGrid = findViewById(R.id.media_grid);
        tvMediaSummary = findViewById(R.id.tv_media_summary);
        mediaStats = findViewById(R.id.tv_media_stats);
        mediaExpired = findViewById(R.id.tv_media_expired);
        mediaInfo = findViewById(R.id.tv_media_info);
        mediaActionRow1 = findViewById(R.id.media_action_row1);
    }
    /* ---------------- 顶栏 ---------------- */

    private void setupTopBar() {
        findViewById(R.id.btn_back).setOnClickListener(v -> {
            if (handleOverlayBack()) return;
            if (page == PAGE_MAPS) showPage(PAGE_TASKS);
            else showPage(PAGE_CONSOLE);
        });
        findViewById(R.id.btn_home).setOnClickListener(v -> showPage(PAGE_CONSOLE));
        btnViewCam.setOnClickListener(v -> {
            if (page != PAGE_CONSOLE) showPage(PAGE_CONSOLE);
            switchView(VIEW_CAM);
        });
        btnViewMap.setOnClickListener(v -> {
            if (page != PAGE_CONSOLE) showPage(PAGE_CONSOLE);
            switchView(VIEW_MAP);
        });
        btnViewLive.setOnClickListener(v -> {
            if (page != PAGE_CONSOLE) showPage(PAGE_CONSOLE);
            switchView(VIEW_LIVE);
        });

        // 模式按钮只显示当前“手动/自动”字样，点击切换模式
        btnMode.setOnClickListener(v -> {
            autoByTask = false;
            boolean next = !autoMode;
            applyAutoMode(next, true);
            toast(next ? "已切换：自动任务" : "已切换：手动操控");
        });

        btnTasks.setOnClickListener(v -> {
            showPage(PAGE_TASKS);
            loadTasksFromDevice();   // 从机载 RK3588 读取任务 JSON
        });
        btnMedia.setOnClickListener(v -> showPage(PAGE_MEDIA));
        btnMaps.setOnClickListener(v -> showPage(PAGE_MAPS));
        setupMapControls();
    }

    /** 点云地图叠加控制条：视角切换、高度裁剪、避障距离配置 */
    private void setupMapControls() {
        mapControls = findViewById(R.id.map_controls);
        topBar = findViewById(R.id.top_bar);
        tvMapFull = null;
        tvMapView = findViewById(R.id.tv_map_view);
        tvMapAvoidVal = findViewById(R.id.tv_map_avoid_val);
        // 默认以机载当前配置为准（连接后 AVOID:GET 同步），读取前/读取失败按关闭处理
        avoidRadiusM = 0f;
        // 实时点云/点云地图默认机头朝上视角
        mapViewMode = 2;
        if (cloudMap != null) cloudMap.setViewMode(mapViewMode);
        if (consoleLiveCloud != null) consoleLiveCloud.setViewMode(mapViewMode);
        if (tvMapView != null) tvMapView.setText("视角: 机头朝上");
        if (mapControls == null) return;
        if (tvMapFull != null) tvMapFull.setOnClickListener(v -> toggleMapMainOrMini());
        tvMapView.setOnClickListener(v -> cycleMapViewMode());
        findViewById(R.id.tv_map_avoid_dec).setOnClickListener(v -> changeAvoidRadius(-0.25f));
        findViewById(R.id.tv_map_avoid_inc).setOnClickListener(v -> changeAvoidRadius(0.25f));
        TextView tvMapClip = findViewById(R.id.tv_map_clip);
        if (tvMapClip != null) {
            tvMapClip.setOnClickListener(v -> {
                if (zclipMap == null) return;
                boolean show = zclipMap.getVisibility() != View.VISIBLE;
                zclipMap.setVisibility(show ? View.VISIBLE : View.GONE);
                styleSeg(tvMapClip, show);
            });
        }
        applyAvoidRadius(false);
        setupZClipPanels();
        if (zclipMap != null) zclipMap.setVisibility(View.GONE);
        setupRightPanel();
        updateMapControlsVisibility();
    }

    /** 将飞行控制、指点飞行、地图选项合并到右上可折叠框 */
    private void setupRightPanel() {
        panelRight = findViewById(R.id.panel_right);
        rightHeader = findViewById(R.id.right_header);
        rightContent = findViewById(R.id.right_content);
        rightCollapse = findViewById(R.id.right_collapse);
        rightTitle = findViewById(R.id.right_title);
        rightTabs = findViewById(R.id.right_tabs);
        tabPanelFlight = findViewById(R.id.tab_panel_flight);
        tabPanelNav = findViewById(R.id.tab_panel_nav);
        tabPanelMap = findViewById(R.id.tab_panel_map);
        rightScroll = findViewById(R.id.right_scroll);
        View sections = findViewById(R.id.right_sections);
        if (panelRight == null || sections == null) return;

        // 移入各功能面板并去掉各自的外框/标题栏，统一由右上框承载
        panels.flight.setBackground(null);
        panels.flight.setPadding(0, 0, 0, 0);
        View flightHeader = (View) findViewById(R.id.flight_collapse).getParent();
        if (flightHeader != null) flightHeader.setVisibility(View.GONE);
        reparentToRight(panels.flight, (ViewGroup) sections);
        panels.flight.setLayoutParams(rightColumnLp());

        panels.nav.setBackground(null);
        panels.nav.setPadding(0, 0, 0, 0);
        View navHeader = (View) findViewById(R.id.nav_collapse).getParent();
        if (navHeader != null) navHeader.setVisibility(View.GONE);
        reparentToRight(panels.nav, (ViewGroup) sections);
        panels.nav.setLayoutParams(rightColumnLp());

        LinearLayout mapSection = new LinearLayout(this);
        mapSection.setOrientation(LinearLayout.VERTICAL);
        mapSection.setLayoutParams(new LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT));
        rightMapSection = mapSection;
        if (mapControls != null) {
            // 地图选项各组控件独立成紧凑胶囊条，外层不加整块底板
            mapControls.setBackground(null);
            mapControls.setPadding(0, 0, 0, 0);
            reparentToRight(mapControls, mapSection);
            LinearLayout.LayoutParams clp = new LinearLayout.LayoutParams(
                    dp(240), ViewGroup.LayoutParams.WRAP_CONTENT);
            clp.gravity = android.view.Gravity.END;
            mapControls.setLayoutParams(clp);
        }
        if (zclipMap != null) {
            LinearLayout.LayoutParams zlp = new LinearLayout.LayoutParams(
                    ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT);
            zlp.topMargin = dp(6);
            if (zclipMap.getParent() instanceof ViewGroup) {
                ((ViewGroup) zclipMap.getParent()).removeView(zclipMap);
            }
            mapSection.addView(zclipMap, zlp);
        }
        ((ViewGroup) sections).addView(mapSection);

        tabPanelFlight.setOnClickListener(v -> selectRightTab(0));
        tabPanelNav.setOnClickListener(v -> selectRightTab(1));
        tabPanelMap.setOnClickListener(v -> selectRightTab(2));
        setupCollapse(rightCollapse, panelRight, "控制面板");
        selectRightTab(rightTab);
        setPanelCollapsed(rightCollapse, panelRight, true);
        if (rightContent != null) {
            rightContent.addOnLayoutChangeListener((v, l, t, r, b, ol, ot, or, ob)
                    -> ui.post(this::clampRightScroll));
        }
        if (panels.tele != null) {
            panels.tele.addOnLayoutChangeListener((v, l, t, r, b, ol, ot, or, ob)
                    -> ui.post(this::clampRightScroll));
        }
    }

    /** 限制右上控制框内容高度，超过遥测面板顶部时改为内部滚动，避免与右下遥测重叠 */
    private void clampRightScroll() {
        if (rightScroll == null || rightContent == null || panelRight == null
                || pageConsole == null || pageConsole.getHeight() <= 0) return;
        if (rightScroll.getVisibility() != View.VISIBLE) return;
        int bottomLimit = pageConsole.getHeight() - dp(8);
        // 地图选项页内容较高（记录当前位置大卡 + 航点管理），允许延伸到屏幕底部，避免按钮被裁半截
        if (rightTab != 2 && panels != null && panels.tele != null
                && panels.tele.getVisibility() == View.VISIBLE
                && panels.tele.getTop() > 0) {
            bottomLimit = Math.min(bottomLimit, panels.tele.getTop() - dp(8));
        }
        int top = panelRight.getTop() + dp(44);
        int maxH = Math.max(dp(80), bottomLimit - top);
        int contentH = rightContent.getHeight();
        if (contentH <= 0) return;
        int desired = Math.min(contentH, maxH);
        ViewGroup.LayoutParams lp = rightScroll.getLayoutParams();
        if (lp.height != desired) {
            lp.height = desired;
            rightScroll.setLayoutParams(lp);
            rightScroll.requestLayout();
        }
    }

    /** 右上框内各功能页统一 240dp 宽、右对齐，与“记录当前位置”按钮左右边界一致 */
    private LinearLayout.LayoutParams rightColumnLp() {
        int w = rightColumnWidthPx > 0 ? rightColumnWidthPx : dp(240);
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(
                w, ViewGroup.LayoutParams.WRAP_CONTENT);
        lp.gravity = android.view.Gravity.END;
        return lp;
    }

    private void reparentToRight(View child, ViewGroup parent) {
        if (child == null) return;
        ViewParent p = child.getParent();
        if (p instanceof ViewGroup) ((ViewGroup) p).removeView(child);
        parent.addView(child, new LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT));
    }

    private void selectRightTab(int idx) {
        if (tabPanelFlight == null) return;
        if (autoMode && idx != 2) idx = 2;
        rightTab = idx;
        // 所有页签统一为「地图选项」样式：外层不加整块底板，仅标题栏与各行控件自身带紧凑背景
        if (panelRight != null) {
            panelRight.setBackground(null);
            panelRight.setPadding(0, 0, 0, 0);
        }
        if (rightHeader != null) {
            ViewGroup.LayoutParams hlp = rightHeader.getLayoutParams();
            rightHeader.setBackgroundResource(R.drawable.bg_panel);
            rightHeader.setPadding(dp(10), 0, dp(10), 0);
            // 标题栏始终按内容自适应宽度，去掉尾部空白
            hlp.width = ViewGroup.LayoutParams.WRAP_CONTENT;
            rightHeader.setLayoutParams(hlp);
        }
        styleSeg(tabPanelFlight, idx == 0);
        styleSeg(tabPanelNav, idx == 1);
        styleSeg(tabPanelMap, idx == 2);
        if (panels != null) {
            if (panels.flight != null) panels.flight.setVisibility(idx == 0 ? View.VISIBLE : View.GONE);
            if (panels.nav != null) panels.nav.setVisibility(idx == 1 ? View.VISIBLE : View.GONE);
        }
        if (rightMapSection != null) {
            rightMapSection.setVisibility(idx == 2 ? View.VISIBLE : View.GONE);
        }
        if (rightScroll != null) rightScroll.scrollTo(0, 0);
        ui.post(this::clampRightScroll);
        ui.postDelayed(this::applyRightColumnWidth, 60);
        ui.postDelayed(this::clampRightScroll, 80);
    }

    /** 右上框内容列宽度跟随标题栏实测宽度，保证各页与标题栏左右边界一致 */
    private void applyRightColumnWidth() {
        if (rightHeader == null) return;
        int w = rightHeader.getWidth();
        if (w <= 0) return;
        rightColumnWidthPx = w;
        applyColumnWidth(panels != null ? panels.flight : null);
        applyColumnWidth(panels != null ? panels.nav : null);
        applyColumnWidth(rightMapSection);
        applyColumnWidth(mapControls);
        applyRightPagesHeight();
    }

    /** 三页内容按各自实际高度显示（不拉齐底部高度），仅标题栏与左右边界对齐，切换页签标题栏不跳动 */
    private void applyRightPagesHeight() {
        applyPageHeight(panels != null ? panels.flight : null);
        applyPageHeight(panels != null ? panels.nav : null);
        applyPageHeight(rightMapSection);
    }

    private void applyPageHeight(View v) {
        if (v == null || v.getLayoutParams() == null) return;
        ViewGroup.LayoutParams lp = v.getLayoutParams();
        if (lp.height == ViewGroup.LayoutParams.WRAP_CONTENT) return;
        lp.height = ViewGroup.LayoutParams.WRAP_CONTENT;
        v.setLayoutParams(lp);
    }

    private void applyColumnWidth(View v) {
        if (v == null || v.getLayoutParams() == null) return;
        ViewGroup.LayoutParams lp = v.getLayoutParams();
        lp.width = rightColumnWidthPx;
        if (lp instanceof FrameLayout.LayoutParams) {
            FrameLayout.LayoutParams flp = (FrameLayout.LayoutParams) lp;
            flp.gravity = Gravity.TOP | Gravity.END;
            flp.topMargin = dp(15);
            flp.bottomMargin = 0;
            flp.rightMargin = dp(21);
        } else if (lp instanceof LinearLayout.LayoutParams) {
            LinearLayout.LayoutParams llp = (LinearLayout.LayoutParams) lp;
            llp.gravity = Gravity.END;
            llp.topMargin = 0;
            llp.bottomMargin = 0;
        }
        v.setLayoutParams(lp);
    }

    /** 绑定高度裁剪面板：点云地图（控制台/执行详情）共享同一裁剪状态，实时点云（已采点云/地图管理）共享同一裁剪状态。 */
    private void setupZClipPanels() {
        zclipMap = findViewById(R.id.zclip_map);
        zclipExecMap = findViewById(R.id.zclip_exec_map);
        zclipExecCloud = findViewById(R.id.zclip_exec_cloud);
        zclipMlive = findViewById(R.id.zclip_mlive);
        ZClipPanel.Listener mapListener = new ZClipPanel.Listener() {
            @Override
            public void onRangeChanged(float lo, float hi) {
                if (cloudMap == null || !cloudMap.hasCloud()) return;
                cloudMap.setZRange(lo, hi);
                syncMapZClipToOthers();
                refreshAllZPanels();
            }

            @Override
            public void onReset() {
                if (cloudMap == null || !cloudMap.hasCloud()) return;
                cloudMap.resetZRange();
                syncMapZClipToOthers();
                refreshAllZPanels();
            }
        };
        if (zclipMap != null) zclipMap.setListener(mapListener);
        if (zclipExecMap != null) zclipExecMap.setListener(mapListener);
        ZClipPanel.Listener cloudListener = new ZClipPanel.Listener() {
            @Override
            public void onRangeChanged(float lo, float hi) {
                if (execCloud == null || !execCloud.hasCloudData()) return;
                execCloud.setZRange(lo, hi);
                syncCloudZToLive();
                refreshAllZPanels();
            }

            @Override
            public void onReset() {
                if (execCloud == null || !execCloud.hasCloudData()) return;
                execCloud.resetZRange();
                syncCloudZToLive();
                refreshAllZPanels();
            }
        };
        if (zclipExecCloud != null) zclipExecCloud.setListener(cloudListener);
        if (zclipMlive != null) zclipMlive.setListener(cloudListener);
        refreshAllZPanels();
    }

    /** 把云地图的裁剪范围同步到执行详情地图与现场建任务地图（未加载点云的视图忽略）。 */
    private void syncMapZClipToOthers() {
        if (cloudMap == null || !cloudMap.hasCloud()) return;
        boolean clip = cloudMap.isZClipActive();
        float lo = cloudMap.getClipLo(), hi = cloudMap.getClipHi();
        applyMapClip(execMap, clip, lo, hi);
        applyMapClip(quickTaskMap, clip, lo, hi);
    }

    private static void applyMapClip(PointCloudMapView v, boolean clip, float lo, float hi) {
        if (v == null || !v.hasCloud()) return;
        if (clip) v.setZRange(lo, hi);
        else v.resetZRange();
    }

    /** 把「已采点云」的裁剪范围同步到地图管理/控制台实时点云。 */
    private void syncCloudZToLive() {
        if (execCloud == null) return;
        if (execCloud.hasCloudData()) {
            if (mapLiveCloud != null && mapLiveCloud.hasCloudData()) {
                if (execCloud.isZClipActive()) {
                    mapLiveCloud.setZRange(execCloud.getClipLo(), execCloud.getClipHi());
                } else {
                    mapLiveCloud.resetZRange();
                }
            }
            if (consoleLiveCloud != null && consoleLiveCloud.hasCloudData()) {
                if (execCloud.isZClipActive()) {
                    consoleLiveCloud.setZRange(execCloud.getClipLo(), execCloud.getClipHi());
                } else {
                    consoleLiveCloud.resetZRange();
                }
            }
        }
    }

    /** 刷新所有高度裁剪面板显示（无点云时禁用）。 */
    private void refreshAllZPanels() {
        bindMapZPanel(zclipMap, cloudMap);
        bindMapZPanel(zclipExecMap, cloudMap);
        bindCloudZPanel(zclipExecCloud, execCloud);
        bindCloudZPanel(zclipMlive, mapLiveCloud);
    }

    private static void bindMapZPanel(ZClipPanel p, PointCloudMapView v) {
        if (p == null) return;
        if (v == null || !v.hasCloud()) {
            p.setNoData();
            return;
        }
        p.bind(v.getZMin(), v.getZMax(), v.getClipLo(), v.getClipHi(), v.isZClipActive());
    }

    private static void bindCloudZPanel(ZClipPanel p, PointCloudView v) {
        if (p == null) return;
        if (v == null || !v.hasCloudData()) {
            p.setNoData();
            return;
        }
        p.bind(v.getZMin(), v.getZMax(), v.getClipLo(), v.getClipHi(), v.isZClipActive());
    }

    /** 地图选项“大屏/小窗”：在视频左下小窗与主画面大屏之间切换当前地图/实时点云视图 */
    private void toggleMapMainOrMini() {
        if (viewMode == VIEW_CAM) {
            expandMiniView();
            return;
        }
        if (viewMode == VIEW_LIVE) {
            miniType = 2;
        } else {
            miniType = layerSel == 0 ? 1 : 0;
        }
        selectMiniType(miniType);
        switchView(VIEW_CAM);
    }

    private void setupMiniWindow() {
        panelMini = findViewById(R.id.panel_mini);
        panelMini2 = findViewById(R.id.panel_mini2);
        mini2Content = findViewById(R.id.mini2_content);
        mini2VideoBox = findViewById(R.id.mini2_video_box);
        mini2TabVideo = findViewById(R.id.mini2_tab_video);
        mini2TabSat = findViewById(R.id.mini2_tab_sat);
        mini2TabCloud = findViewById(R.id.mini2_tab_cloud);
        mini2TabLive = findViewById(R.id.mini2_tab_live);
        mini2Collapse = findViewById(R.id.mini2_collapse);
        mini2Header = findViewById(R.id.mini2_header);
        miniFlyMap = findViewById(R.id.mini_fly_map);
        miniCloudMap = findViewById(R.id.mini_cloud_map);
        miniLiveCloud = findViewById(R.id.mini_live_cloud);
        if (miniLiveCloud != null) miniLiveCloud.setViewMode(mapViewMode);
        if (miniFlyMap != null) miniFlyMap.setLayer(FlyMapView.LAYER_SATELLITE);
        if (miniCloudMap != null) {
            miniCloudMap.setCompact(true);
            miniCloudMap.setDeviceMarkColor(0xFF22C55E);
        }
        if (mini2TabVideo != null) {
            styleSeg(mini2TabVideo, true);
            styleSeg(mini2TabSat, false);
            styleSeg(mini2TabCloud, false);
            styleSeg(mini2TabLive, false);
            mini2TabVideo.setOnClickListener(v -> selectMini2Type(0));
            mini2TabSat.setOnClickListener(v -> selectMini2Type(1));
            mini2TabCloud.setOnClickListener(v -> selectMini2Type(2));
            mini2TabLive.setOnClickListener(v -> selectMini2Type(3));
        }
        if (mini2Collapse != null) {
            mini2Collapse.setOnClickListener(v -> {
                mini2Collapsed = !mini2Collapsed;
                updateMini2Layers();
            });
            mini2Collapse.setText("▾ 收起");
        }
        miniContent = findViewById(R.id.mini_content);
        miniTabSat = findViewById(R.id.mini_tab_sat);
        miniTabCloud = findViewById(R.id.mini_tab_cloud);
        miniTabLive = findViewById(R.id.mini_tab_live);
        miniCollapse = findViewById(R.id.mini_collapse);
        miniHeader = findViewById(R.id.mini_header);
        if (panelMini == null || miniContent == null) return;
        moveViewToMini(flyMap);
        moveViewToMini(cloudMap);
        moveViewToMini(consoleLiveCloud);
        miniTabSat.setOnClickListener(v -> selectMiniType(0));
        miniTabCloud.setOnClickListener(v -> selectMiniType(1));
        miniTabLive.setOnClickListener(v -> selectMiniType(2));
        miniCollapse.setOnClickListener(v -> {
            miniCollapsed = !miniCollapsed;
            updateVideoLayers();
        });
        if (flyMap != null) flyMap.setLayer(FlyMapView.LAYER_SATELLITE);
        styleSeg(miniTabSat, true);
        styleSeg(miniTabCloud, false);
        styleSeg(miniTabLive, false);
        if (miniCollapse != null) miniCollapse.setText("▾ 收起");
    }

    private void selectMiniType(int type) {
        miniType = type;
        styleSeg(miniTabSat, type == 0);
        styleSeg(miniTabCloud, type == 1);
        styleSeg(miniTabLive, type == 2);
        if (type == 0 && flyMap != null) flyMap.setLayer(FlyMapView.LAYER_SATELLITE);
        updateVideoLayers();
        if (type == 2 && ros2 != null && online) redrawRealtimeClouds();
    }

    /** 小窗放大：将当前小窗内容切到大屏主显示 */
    private void expandMiniView() {
        if (miniType == 0) {
            layerSel = 1;
            if (flyMap != null) flyMap.setLayer(layerSel);
            switchView(VIEW_MAP);
        } else if (miniType == 1) {
            layerSel = 0;
            switchView(VIEW_MAP);
        } else {
            switchView(VIEW_LIVE);
        }
    }

    private void moveViewToMini(View v) {
        if (v == null || miniContent == null) return;
        ViewParent p = v.getParent();
        if (p == miniContent) {
            v.setLayoutParams(new FrameLayout.LayoutParams(
                    ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.MATCH_PARENT));
            return;
        }
        if (p instanceof ViewGroup) ((ViewGroup) p).removeView(v);
        miniContent.addView(v, new FrameLayout.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.MATCH_PARENT));
        if (v == cloudMap) cloudMap.setCompact(true);
    }

    private void moveViewToMain(View v) {
        if (v == null) return;
        ViewParent p = v.getParent();
        if (p != pageConsole) {
            if (p instanceof ViewGroup) ((ViewGroup) p).removeView(v);
            ((FrameLayout) pageConsole).addView(v, 2, new FrameLayout.LayoutParams(
                    ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.MATCH_PARENT));
        } else {
            v.setLayoutParams(new FrameLayout.LayoutParams(
                    ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.MATCH_PARENT));
        }
        if (v == cloudMap) cloudMap.setCompact(false);
    }

    private void selectMini2Type(int type) {
        mini2Type = type;
        styleSeg(mini2TabVideo, type == 0);
        styleSeg(mini2TabSat, type == 1);
        styleSeg(mini2TabCloud, type == 2);
        styleSeg(mini2TabLive, type == 3);
        if (type == 1 && miniFlyMap != null) miniFlyMap.setLayer(FlyMapView.LAYER_SATELLITE);
        updateMini2Layers();
        if (type == 3 && ros2 != null && online) redrawRealtimeClouds();
    }

    /** 小窗收起时只留“▸ 展开”文字，页签一并隐藏，与右上控制面板的收起形式一致 */
    private void setMiniTabsVisible(View header, boolean expanded, TextView... tabs) {
        for (TextView t : tabs) {
            if (t != null) t.setVisibility(expanded ? View.VISIBLE : View.GONE);
        }
        if (header instanceof LinearLayout) {
            ((LinearLayout) header).setGravity(expanded
                    ? (Gravity.START | Gravity.CENTER_VERTICAL)
                    : (Gravity.END | Gravity.CENTER_VERTICAL));
        }
    }

    /** 收起时面板宽度收到只剩“▸ 展开”，展开恢复 345dp */
    private void setMiniPanelWidth(View panel, boolean collapsed) {
        if (panel == null) return;
        ViewGroup.LayoutParams lp = panel.getLayoutParams();
        int w = collapsed ? ViewGroup.LayoutParams.WRAP_CONTENT : dp(345);
        if (lp.width != w) {
            lp.width = w;
            panel.setLayoutParams(lp);
        }
    }

    private void updateMini2Layers() {
        if (mini2Content != null) {
            mini2Content.setVisibility(mini2Collapsed ? View.GONE : View.VISIBLE);
        }
        if (mini2Collapse != null) mini2Collapse.setText(mini2Collapsed ? "▸ 展开" : "▾ 收起");
        setMiniTabsVisible(mini2Header, !mini2Collapsed, mini2TabVideo, mini2TabSat, mini2TabCloud,
                mini2TabLive);
        setMiniPanelWidth(panelMini2, mini2Collapsed);
        boolean video = mini2Type == 0 && !mini2Collapsed;
        if (mini2VideoBox != null) mini2VideoBox.setVisibility(video ? View.VISIBLE : View.GONE);
        if (miniFlyMap != null) {
            miniFlyMap.setVisibility(mini2Type == 1 && !mini2Collapsed ? View.VISIBLE : View.GONE);
        }
        if (miniCloudMap != null) {
            miniCloudMap.setVisibility(mini2Type == 2 && !mini2Collapsed ? View.VISIBLE : View.GONE);
        }
        if (miniLiveCloud != null) {
            miniLiveCloud.setVisibility(mini2Type == 3 && !mini2Collapsed ? View.VISIBLE : View.GONE);
        }
        if (video) {
            attachPlayerToMini();
            if (playerView != null) playerView.setVisibility(View.VISIBLE);
        } else if (playerView != null && page == PAGE_CONSOLE) {
            // 小窗收起或切到非视频内容时隐藏播放器，避免 SurfaceView 叠在地图/点云背景上
            playerView.setVisibility(View.GONE);
        }
        if (mini2Type == 3 && !mini2Collapsed && ros2 != null && online) {
            redrawRealtimeClouds();
        }
    }

    /** 把 RTSP 播放器挂到地图/实时点云页左下角小窗 */
    private void attachPlayerToMini() {
        if (playerView == null || mini2VideoBox == null) return;
        if (playerView.getParent() == mini2VideoBox) return;
        ViewParent p = playerView.getParent();
        if (p instanceof ViewGroup) ((ViewGroup) p).removeView(playerView);
        mini2VideoBox.addView(playerView, new FrameLayout.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.MATCH_PARENT));
    }

    /** 把 RTSP 播放器挂回视频主画面 */
    private void attachPlayerToMain() {
        if (playerView == null || pageConsole == null) return;
        if (playerView.getParent() == pageConsole) return;
        ViewParent p = playerView.getParent();
        if (p instanceof ViewGroup) ((ViewGroup) p).removeView(playerView);
        FrameLayout pc = (FrameLayout) pageConsole;
        int idx = Math.min(1, pc.getChildCount());
        pc.addView(playerView, idx, new FrameLayout.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.MATCH_PARENT));
    }

    private void cycleMapViewMode() {
        mapViewMode = (mapViewMode + 1) % 3;
        cloudMap.setViewMode(mapViewMode);
        if (consoleLiveCloud != null) consoleLiveCloud.setViewMode(mapViewMode);
        if (miniLiveCloud != null) miniLiveCloud.setViewMode(mapViewMode);
        if (tvMapView != null) {
            tvMapView.setText(mapViewMode == 0 ? "视角: 俯视"
                    : (mapViewMode == 1 ? "视角: 跟随" : "视角: 机头朝上"));
        }
        toast(mapViewMode == 0 ? "视角：全图俯视"
                : (mapViewMode == 1 ? "视角：跟随设备" : "视角：机头朝上"));
    }

    private void changeAvoidRadius(float delta) {
        // 以当前配置最近的 0.25m 刻度为基准步进，范围 0~5m（0 为关闭）
        float base = Math.round(avoidRadiusM / 0.25f) * 0.25f;
        float next = Math.max(0.0f, Math.min(5.0f, base + delta));
        next = Math.round(next * 100f) / 100f;
        if (Math.abs(next - avoidRadiusM) < 0.001f) return;
        avoidRadiusM = next;
        applyAvoidRadius(true);
    }

    private void applyAvoidRadius(boolean sendToDevice) {
        if (cloudMap != null) cloudMap.setAvoidRadius(avoidRadiusM);
        if (execMap != null) execMap.setAvoidRadius(avoidRadiusM);
        if (tvMapAvoidVal != null) {
            tvMapAvoidVal.setText(avoidRadiusM <= 0.001f
                    ? "避障 关闭(0m)"
                    : String.format(Locale.US, "避障 %.2fm", avoidRadiusM));
        }
        getSharedPreferences("robot_app", MODE_PRIVATE).edit()
                .putFloat("avoid_radius", avoidRadiusM).apply();
        if (sendToDevice && ros2 != null && online) {
            ros2.callRobotCommand(String.format(Locale.US, "AVOID:SET:%.2f", avoidRadiusM),
                    (ok, msg) -> runOnUiThread(() -> {
                        if (!ok && msg != null && !msg.isEmpty()) toast(msg);
                    }));
        }
    }

    private void syncAvoidConfigFromDevice() {
        if (ros2 == null) return;
        ros2.callRobotCommand("AVOID:GET", (ok, msg) -> runOnUiThread(() -> {
            if (destroyFlag) return;
            float r = 0f;
            if (ok && msg != null) {
                try {
                    JSONObject o = new JSONObject(msg.trim());
                    r = (float) o.optDouble("radius", 0.0);
                } catch (Exception ignored) {
                    r = 0f;
                }
            }
            // 读不到配置即按关闭（0m）处理
            r = Math.max(0.0f, Math.min(5.0f, r));
            avoidRadiusM = r;
            applyAvoidRadius(false);
        }));
    }

    private void updateMapControlsVisibility() {
        boolean show = page == PAGE_CONSOLE;
        if (panelRight != null) panelRight.setVisibility(show ? View.VISIBLE : View.GONE);
        if (mapControls != null) mapControls.setVisibility(View.VISIBLE);
        // 高度裁剪默认收起，点击“高度裁剪”按钮展开
        if (topBar != null) topBar.setVisibility(View.VISIBLE);
    }

    /** 分段按钮样式：选中态高亮+加粗（原型 .segm 激活样式） */
    private static void styleSeg(android.widget.TextView v, boolean selected) {
        v.setSelected(selected);
        v.setTypeface(null, selected ? android.graphics.Typeface.BOLD : android.graphics.Typeface.NORMAL);
    }

    private void refreshModeSegment() {
        if (btnMode != null) {
            btnMode.setText(autoMode ? R.string.auto : R.string.manual);
        }
    }

    /** 切换手动/自动模式：同步按钮、右上页签可见性，并按需下发机载 MODE 指令 */
    private void applyAutoMode(boolean auto, boolean sendCmd) {
        if (autoMode == auto) return;
        autoMode = auto;
        syncWaypointsToCloud();
        refreshModeSegment();
        setAutoPanelsVisible(!autoMode);
        if (sendCmd && ros2 != null) {
            ros2.callRobotCommand(autoMode ? "MODE:auto" : "MODE:manual", null);
        }
    }

    /** App 启动任务时临时切到自动模式；任务结束或终止后恢复手动 */
    private void enterAutoForTask() {
        if (autoMode) return;
        autoByTask = true;
        applyAutoMode(true, true);
    }

    private void leaveAutoAfterTask() {
        if (!autoByTask) return;
        autoByTask = false;
        if (autoMode) {
            applyAutoMode(false, true);
            toast("任务结束：已切回手动操控");
        }
    }

    /** 电量按钮高亮与遥测面板显隐联动 */
    private void applyTelePanelVisibility() {
        panels.tele.setVisibility(telePanelVisible ? View.VISIBLE : View.GONE);
        tvBattery.setBackgroundResource(telePanelVisible
                ? R.drawable.bg_btn_primary : R.drawable.bg_chip);
    }

    private void switchView(int mode) {
        boolean wasCam = viewMode == VIEW_CAM;
        viewMode = mode;
        styleSeg(btnViewCam, mode == VIEW_CAM);
        styleSeg(btnViewMap, mode == VIEW_MAP);
        styleSeg(btnViewLive, mode == VIEW_LIVE);
        if (mode == VIEW_MAP && navTmpMode) {
            flyMap.setPickMode(layerSel != 0);
            cloudMap.setPickMode(layerSel == 0);
            toast("点击地图选择临时航点");
        } else {
            flyMap.setPickMode(false);
            cloudMap.setPickMode(false);
        }
        // 地图/实时点云页左下角小窗持续显示视频，保持 RTSP 拉流
        if (rtsp != null && !rtspPlaying) {
            rtspPlaying = false;
            rtsp.start();
        }
        if (mode == VIEW_LIVE && ros2 != null && online) redrawRealtimeClouds();
        updateVideoLayers();
    }

    private void updateVideoLayers() {
        boolean cam = viewMode == VIEW_CAM;
        boolean map = viewMode == VIEW_MAP;
        boolean live = viewMode == VIEW_LIVE;
        boolean cloud = map && layerSel == 0;

        if (cam) {
            // 视频页：三幅地图/点云视图统一停靠到左下角小窗，避免遮挡视频
            moveViewToMini(flyMap);
            moveViewToMini(cloudMap);
            moveViewToMini(consoleLiveCloud);
            if (miniType == 0 && flyMap != null && flyMap.getLayer() != FlyMapView.LAYER_SATELLITE) {
                flyMap.setLayer(FlyMapView.LAYER_SATELLITE);
            }
        }
        if (panelMini != null) {
            boolean showMini = cam;
            panelMini.setVisibility(showMini ? View.VISIBLE : View.GONE);
            if (showMini) {
                if (miniContent != null) {
                    miniContent.setVisibility(miniCollapsed ? View.GONE : View.VISIBLE);
                }
                if (miniCollapse != null) miniCollapse.setText(miniCollapsed ? "▸ 展开" : "▾ 收起");
                setMiniTabsVisible(miniHeader, !miniCollapsed, miniTabSat, miniTabCloud, miniTabLive);
                setMiniPanelWidth(panelMini, miniCollapsed);
                flyMap.setVisibility(miniType == 0 && !miniCollapsed ? View.VISIBLE : View.GONE);
                cloudMap.setVisibility(miniType == 1 && !miniCollapsed ? View.VISIBLE : View.GONE);
                if (consoleLiveCloud != null) {
                    consoleLiveCloud.setVisibility(
                            miniType == 2 && !miniCollapsed ? View.VISIBLE : View.GONE);
                }
                if (!miniCollapsed && miniType == 2 && ros2 != null && online) {
                    redrawRealtimeClouds();
                }
            }
        }
        if (map) {
            View target = cloud ? cloudMap : flyMap;
            moveViewToMain(target);
            target.setVisibility(View.VISIBLE);
            View other = cloud ? flyMap : cloudMap;
            other.setVisibility(View.GONE);
            if (consoleLiveCloud != null) consoleLiveCloud.setVisibility(View.GONE);
            if (cloud && (lastPcdCloud == null || lastPcdCount <= 0)) {
                // 仅本地还没有点云时才请求机载重发（含 App 端 10s 防抖、服务端 2s 防抖），
                // 已有数据（本地缓存或已收齐）不再重复拉取，避免反复传输与进度条闪烁
                ros2.requestPcdRefresh();
            }
            if (tvMapLayer != null) {
                tvMapLayer.setVisibility(View.VISIBLE);
                tvMapLayer.setText("🗺 " + (layerSel == 0 ? "点云地图" : flyMap.layerName()) + " ▾");
            }
        } else if (live) {
            moveViewToMain(consoleLiveCloud);
            if (consoleLiveCloud != null) consoleLiveCloud.setVisibility(View.VISIBLE);
            flyMap.setVisibility(View.GONE);
            cloudMap.setVisibility(View.GONE);
            if (tvMapLayer != null) tvMapLayer.setVisibility(View.GONE);
        } else {
            if (tvMapLayer != null) tvMapLayer.setVisibility(View.GONE);
        }
        if (consoleLiveCloud != null) consoleLiveCloud.setPickMode(live);
        // 地图/实时点云页左下角小窗：与视频页小窗同样可收起/放大，小窗内容为视频画面
        boolean showMini2 = (map || live) && page == PAGE_CONSOLE;
        if (panelMini2 != null) {
            panelMini2.setVisibility(showMini2 ? View.VISIBLE : View.GONE);
            if (showMini2) {
                updateMini2Layers();
            } else if (cam) {
                attachPlayerToMain();
            }
        }
        if (cam) attachPlayerToMain();
        // 仅视频页或小窗视频展开时显示播放器；其余场景显式隐藏，避免叠到点云/地图背景
        boolean playerVisible = cam || (showMini2 && mini2Type == 0 && !mini2Collapsed);
        if (playerView != null) {
            playerView.setVisibility(playerVisible ? View.VISIBLE : View.GONE);
        }
        if (videoPlaceholder != null) videoPlaceholder.setVisibility(View.GONE);
        if (tvMapFull != null) tvMapFull.setText(cam ? "⛶ 大屏" : "🗗 小窗");
        updateMapControlsVisibility();
    }

    /* ---------------- 操控台 ---------------- */

    private void setupConsole() {
        tvMapLayer.setOnClickListener(v -> {
            layerSel = (layerSel + 1) % 2;
            if (layerSel == 0) {
                // 打开点云图层时向机载请求重发点云（覆盖服务早于 App 启动/断线重连场景）
                ros2.requestPcdRefresh();
            }
            if (layerSel != 0) {
                flyMap.setLayer(layerSel);
            }
            // 点云层与航图层均支持取点，按当前可见图层挂载
            cloudMap.setPickMode(navTmpMode && layerSel == 0);
            flyMap.setPickMode(navTmpMode && layerSel != 0);
            updateVideoLayers();
            toast("图层：" + (layerSel == 0 ? "点云地图" : flyMap.layerName()));
        });

        setupCollapse(findViewById(R.id.tele_collapse), panels.tele, "遥测读数");
        setupCollapse(findViewById(R.id.flight_collapse), panels.flight, "飞行控制");
        setupCollapse(findViewById(R.id.nav_collapse), panels.nav, "指点飞行");
        setupCollapse(findViewById(R.id.service_collapse), panels.service, "服务控制");

        // 顶栏电量按钮：点击切换遥测数据面板显隐（显示时蓝底高亮，隐藏时恢复普通样式）
        tvBattery.setOnClickListener(v -> {
            telePanelVisible = !telePanelVisible;
            applyTelePanelVisibility();
        });
        applyTelePanelVisibility(); // 进入APP默认显示遥测面板，电量按钮蓝底高亮

        btnTakeoff.setOnClickListener(v -> {
            Telemetry t = latestTelemetry;
            if (t != null && t.flying) {
                ros2.callRobotCommand("FLIGHT:land", null);
                toast("已发送：一键降落");
            } else {
                ros2.sendUavCommand(String.format(Locale.US, "TAKEOFF:%.1f", RobotConfig.TAKEOFF_HEIGHT_M));
                toast("已发送：起飞至 " + (int) RobotConfig.TAKEOFF_HEIGHT_M + "m");
            }
        });
        findViewById(R.id.btn_rtl).setOnClickListener(v -> {
            ros2.callRobotCommand("FLIGHT:rtl", null);
            toast("已发送：返航");
        });
        findViewById(R.id.btn_hover).setOnClickListener(v -> {
            ros2.callRobotCommand("FLIGHT:hover", null);
            toast("已发送：悬停");
        });

        findViewById(R.id.btn_nav_wp).setOnClickListener(v -> {
            navTmpMode = false;
            findViewById(R.id.nav_wp_container).setVisibility(View.VISIBLE);
            findViewById(R.id.nav_tmp_container).setVisibility(View.GONE);
            findViewById(R.id.btn_nav_wp).setSelected(true);
            findViewById(R.id.btn_nav_tmp).setSelected(false);
            flyMap.setPickMode(false);
            cloudMap.setPickMode(false);
            loadPresetPoints(); // 打开已标注航点页签时从机载刷新列表
        });
        findViewById(R.id.btn_nav_tmp).setOnClickListener(v -> {
            navTmpMode = true;
            findViewById(R.id.nav_wp_container).setVisibility(View.GONE);
            findViewById(R.id.nav_tmp_container).setVisibility(View.VISIBLE);
            findViewById(R.id.btn_nav_wp).setSelected(false);
            findViewById(R.id.btn_nav_tmp).setSelected(true);
            switchView(VIEW_MAP);
            flyMap.setPickMode(layerSel != 0);
            cloudMap.setPickMode(layerSel == 0);
            toast("点击地图选择临时航点");
        });
        findViewById(R.id.btn_nav_wp).setSelected(true);

        tvNavWp.setText(flyMap.waypointLabel(wpIndex) + " ▾");
        tvNavWp.setOnClickListener(v -> showWaypointDropdown());
        findViewById(R.id.btn_go_wp).setOnClickListener(v -> {
            if (flyMap.getWaypointCount() == 0) {
                toast("暂无航点");
                return;
            }
            float h = currentNavHeight();
            sendGoto(flyMap.waypointX(wpIndex), flyMap.waypointY(wpIndex), h, currentNavYaw());
        });

        setupRepeatButton(findViewById(R.id.btn_nav_dec), () -> changeHeight(-0.5f));
        setupRepeatButton(findViewById(R.id.btn_nav_inc), () -> changeHeight(0.5f));
        setupRepeatButton(findViewById(R.id.btn_nav_yaw_dec), () -> changeYaw(-5f));
        setupRepeatButton(findViewById(R.id.btn_nav_yaw_inc), () -> changeYaw(5f));
        // X/Y 步进 0.1m，实时刷新地图临时点渲染（支持长按连发）
        setupRepeatButton(findViewById(R.id.btn_nav_x_dec), () -> {
            etNavX.setText(fmtM(parseInput(etNavX, mapToMeters(tempX)) - 0.1f));
            setTempPointFromInputs();
        });
        setupRepeatButton(findViewById(R.id.btn_nav_x_inc), () -> {
            etNavX.setText(fmtM(parseInput(etNavX, mapToMeters(tempX)) + 0.1f));
            setTempPointFromInputs();
        });
        setupRepeatButton(findViewById(R.id.btn_nav_y_dec), () -> {
            etNavY.setText(fmtM(parseInput(etNavY, mapToMeters(tempY)) - 0.1f));
            setTempPointFromInputs();
        });
        setupRepeatButton(findViewById(R.id.btn_nav_y_inc), () -> {
            etNavY.setText(fmtM(parseInput(etNavY, mapToMeters(tempY)) + 0.1f));
            setTempPointFromInputs();
        });
        findViewById(R.id.btn_go_tmp).setOnClickListener(v -> {
            if (!hasTempPoint) {
                toast("请先在地图上取点");
                return;
            }
            setTempPointFromInputs();
            sendGoto(tempX, tempY, currentNavHeight(), currentNavYaw());
        });
        // 飞机定位：以当前 X/Y/Z/偏航数值向 lidar_localization 发送初始位姿（/initialpose），
        // 用于非原点起飞时的临时地图匹配
        findViewById(R.id.btn_aircraft_locate).setOnClickListener(v -> sendAircraftInitialPose());
        // 临时点 -> 航点：加入已标注航点列表并同步机载（按点云 MD5 存储）
        findViewById(R.id.btn_add_wp).setOnClickListener(v -> {
            if (!hasTempPoint) {
                toast("请先在地图上取点");
                return;
            }
            setTempPointFromInputs();
            float h = currentNavHeight();
            float yaw = currentNavYaw();
            float mx = mapToMeters(tempX);
            float my = mapToMeters(tempY);
            String name = flyMap.addWaypoint(tempX, tempY, h, yaw);
            syncWaypointsToCloud();
            toast("航点 " + name + " 已加入列表，正在同步机载...");
            ros2.callRobotCommand(String.format(Locale.US, "WAYPT:ADD:%.2f:%.2f:%.1f:%.1f", mx, my, h, yaw),
                    (ok, msg) -> toast(msg != null && !msg.isEmpty() ? msg : (ok ? "机载已保存" : "同步失败")));
        });

        // 航图取点后关闭取点模式；点云图保持取点模式，可连续点击/拖拽变更位置与偏航
        flyMap.setOnPointPickListener((x, y, yaw) -> onMapPointPicked(x, y, yaw, false));
        cloudMap.setOnPointPickListener((x, y, yaw) -> onMapPointPicked(x, y, yaw, true));

        btnSvcCollect.setOnClickListener(v -> toggleService(RobotConfig.UNIT_COLLECT));
        btnSvcVideo.setOnClickListener(v -> toggleService(RobotConfig.UNIT_VIDEO));
        btnSvcLocate.setOnClickListener(v -> toggleService(RobotConfig.UNIT_LOCATE));

        syncWaypointsToCloud();
        refreshModeSegment();
        setupMiniWindow();
        // 默认自动模式：启动即隐藏飞行控制与指点飞行面板
        setAutoPanelsVisible(!autoMode);
        ui.removeCallbacks(consoleLiveTick);
        ui.postDelayed(consoleLiveTick, EXEC_GRID_REFRESH_MS);
    }
    private float tempX;
    private float tempY;
    private float tempYaw;

    /** 航图/点云图取点回调：记录坐标与偏航（拖拽方向，NaN 表示单击保持原偏航），填入输入框并渲染标记 */
    private void onMapPointPicked(float x, float y, float yawDeg, boolean keepPick) {
        hasTempPoint = true;
        tempX = x;
        tempY = y;
        etNavX.setText(fmtM(mapToMeters(x)));
        etNavY.setText(fmtM(mapToMeters(y)));
        if (!Float.isNaN(yawDeg)) {
            navYaw = normalizeYaw(yawDeg);
            if (etNavYaw != null) etNavYaw.setText(String.format(Locale.US, "%.0f", navYaw));
        }
        updateTempPointRender();
        if (!keepPick) {
            flyMap.setPickMode(false);
            cloudMap.setPickMode(false);
        }
        if (Float.isNaN(yawDeg)) {
            toast("已标注临时航点，可微调 X/Y/Z/偏航");
        } else {
            toast(String.format(Locale.US, "已标注临时航点，偏航 %.0f°，可微调 X/Y/Z/偏航", navYaw));
        }
    }

    /** 同步两幅地图的临时点渲染（标记均为绿色箭头，按偏航角指向） */
    private void updateTempPointRender() {
        float h = currentNavHeight();
        float yaw = currentNavYaw();
        flyMap.setTempPoint(tempX, tempY, h, yaw);
        cloudMap.setTempPoint(tempX, tempY, h, yaw);
    }

    /** 同步已标注航点到地图页，并镜像到实时点云页（保持与地图页一致的航线叠加） */
    private void syncWaypointsToCloud() {
        int n = flyMap.getWaypointCount();
        float[] xs = new float[n];
        float[] ys = new float[n];
        float[] zs = new float[n];
        float[] heads = new float[n];
        String[] labels = new String[n];
        for (int i = 0; i < n; i++) {
            xs[i] = flyMap.waypointX(i);
            ys[i] = flyMap.waypointY(i);
            zs[i] = flyMap.waypointZ(i);
            heads[i] = flyMap.waypointYaw(i);
            labels[i] = flyMap.waypointLabel(i);
        }
        mapRouteNX = xs;
        mapRouteNY = ys;
        mapRouteLabels = labels;
        mapRouteHeads = heads;
        mapRouteZs = zs;
        applyMapRouteToViews();
    }

    /** 控制台点云地图/实时点云叠加当前执行任务的任务点与连线（任务结束/终止后恢复已标注航点） */
    private void showTaskWaypointsOnCloud(TaskItem task) {
        if (cloudMap == null) return;
        if (task == null || task.points.isEmpty()) {
            syncWaypointsToCloud();
            return;
        }
        int n = task.points.size();
        float[] xs = new float[n];
        float[] ys = new float[n];
        float[] heads = new float[n];
        float[] zs = new float[n];
        String[] labels = new String[n];
        for (int i = 0; i < n; i++) {
            TaskItem.Point p = task.points.get(i);
            xs[i] = p.x;
            ys[i] = p.y;
            heads[i] = p.w;
            zs[i] = p.height;
            labels[i] = p.name;
        }
        mapRouteNX = xs;
        mapRouteNY = ys;
        mapRouteLabels = labels;
        mapRouteHeads = heads;
        mapRouteZs = zs;
        applyMapRouteToViews();
    }

    /** 把当前地图页航线同步到点云地图/小窗，以及实时点云页面（地图页归一化坐标转 ENU 米） */
    private void applyMapRouteToViews() {
        if (cloudMap != null) {
            cloudMap.setWaypoints(mapRouteNX, mapRouteNY, mapRouteLabels, mapRouteHeads, mapRouteZs);
        }
        if (miniCloudMap != null) {
            miniCloudMap.setWaypoints(mapRouteNX, mapRouteNY, mapRouteLabels, mapRouteHeads, mapRouteZs);
        }
        // 建图标记点非空时实时点云显示标记点；否则实时点云与地图页航线保持一致
        if (mapMarkPicked == null || mapMarkPicked.isEmpty()) {
            applyMapRouteToLiveClouds();
        }
    }

    /** 航点归一化坐标 -> 实时点云视图的 ENU 米坐标并应用 */
    private void applyMapRouteToLiveClouds() {
        int n = mapRouteNX != null && mapRouteNY != null
                ? Math.min(mapRouteNX.length, mapRouteNY.length) : 0;
        float[] xs = null, ys = null;
        String[] labels = null;
        float[] zs = null, heads = null;
        if (n > 0) {
            xs = new float[n];
            ys = new float[n];
            labels = mapRouteLabels;
            zs = mapRouteZs;
            heads = mapRouteHeads;
            for (int i = 0; i < n; i++) {
                xs[i] = mapToMeters(mapRouteNX[i]);
                ys[i] = mapToMeters(mapRouteNY[i]);
            }
        }
        if (consoleLiveCloud != null) consoleLiveCloud.setWaypoints(xs, ys, labels, zs, heads);
        if (miniLiveCloud != null) miniLiveCloud.setWaypoints(xs, ys, labels, zs, heads);
        if (mapLiveCloud != null) mapLiveCloud.setWaypoints(xs, ys, labels, zs, heads);
        if (execCloud != null) execCloud.setWaypoints(xs, ys, labels, zs, heads);
    }
    private Telemetry latestTelemetry;
    private void setupCollapse(final TextView toggle, final View panel, final String name) {
        View.OnClickListener click = v -> {
            boolean collapsed = Boolean.TRUE.equals(toggle.getTag());
            setPanelCollapsed(toggle, panel, !collapsed);
        };
        // 仅“箭头+收起/展开”文字本身响应，避免点到同排页签也触发收起
        toggle.setOnClickListener(click);
    }

    /** 收起/展开面板内容（保留标题行，含收起/展开按钮） */
    private void setPanelCollapsed(final TextView toggle, final View panel, boolean collapsed) {
        ViewGroup group = (ViewGroup) panel;
        // 标题行（含收起/展开按钮）始终保留，否则收起后按钮一并隐藏、面板无法再展开
        View titleRow = toggle;
        while (titleRow.getParent() != null && titleRow.getParent() != group) {
            titleRow = (View) titleRow.getParent();
        }
        for (int i = 0; i < group.getChildCount(); i++) {
            View child = group.getChildAt(i);
            if (child == titleRow) {
                continue;
            }
            child.setVisibility(collapsed ? View.GONE : View.VISIBLE);
        }
        if (!collapsed) {
            // expand: restore tab-exclusive visibility (wp vs tmp)
            View wpContainer = group.findViewById(R.id.nav_wp_container);
            if (wpContainer != null) {
                wpContainer.setVisibility(navTmpMode ? View.GONE : View.VISIBLE);
                group.findViewById(R.id.nav_tmp_container).setVisibility(navTmpMode ? View.VISIBLE : View.GONE);
            }
        }
        toggle.setTag(collapsed);
        toggle.setText(collapsed ? "▸ 展开" : "▾ 收起");
        // 右侧两个面板收起时同步收窄宽度，避免遮挡画面
        if (panel == panelRight) {
            // 收起只显示标题；展开后页签收在标题栏内切换，不再单独占一行
            if (rightTitle != null) rightTitle.setVisibility(collapsed ? View.VISIBLE : View.GONE);
            if (rightTabs != null) rightTabs.setVisibility(collapsed ? View.GONE : View.VISIBLE);
            // 宽度由标题栏内容自适应，这里只保证 wrap_content
            ViewGroup.LayoutParams lp = panel.getLayoutParams();
            if (lp.width != ViewGroup.LayoutParams.WRAP_CONTENT) {
                lp.width = ViewGroup.LayoutParams.WRAP_CONTENT;
                panel.setLayoutParams(lp);
            }
        } else if (panels != null && panel == panels.tele) {
            ViewGroup.LayoutParams lp = panel.getLayoutParams();
            int w = dp(collapsed ? 170 : 345);
            if (lp.width != w) {
                lp.width = w;
                panel.setLayoutParams(lp);
            }
        }
        ui.post(this::clampRightScroll);
        ui.postDelayed(this::applyRightColumnWidth, 60);
    }

    /** 自动模式仅保留地图选项页签，手动模式显示飞行控制/指点飞行/地图选项三个页签 */
    private void setAutoPanelsVisible(boolean visible) {
        int v = visible ? View.VISIBLE : View.GONE;
        if (tabPanelFlight != null) tabPanelFlight.setVisibility(v);
        if (tabPanelNav != null) tabPanelNav.setVisibility(v);
        if (!visible && rightTab != 2) rightTab = 2;
        selectRightTab(rightTab);
    }

    private float currentNavHeight() {
        if (etNavHeight != null) {
            try {
                float h = Float.parseFloat(etNavHeight.getText().toString().trim());
                float clamped = Math.max(RobotConfig.NAV_HEIGHT_MIN, Math.min(RobotConfig.NAV_HEIGHT_MAX, h));
                if (clamped != h) {
                    etNavHeight.setText(String.format(Locale.US, "%.1f", clamped));
                }
                navHeight = clamped;
            } catch (NumberFormatException ignored) {
                etNavHeight.setText(String.format(Locale.US, "%.1f", navHeight));
            }
        }
        return navHeight;
    }

    private void changeHeight(float delta) {
        navHeight = Math.max(RobotConfig.NAV_HEIGHT_MIN, Math.min(RobotConfig.NAV_HEIGHT_MAX, navHeight + delta));
        etNavHeight.setText(String.format(Locale.US, "%.1f", navHeight));
        if (hasTempPoint) updateTempPointRender();
    }

    /** 规范化偏航角到 (-180, 180] 度 */
    private static float normalizeYaw(float deg) {
        float y = deg % 360f;
        if (y > 180f) y -= 360f;
        if (y <= -180f) y += 360f;
        return y;
    }

    /** 读取偏航输入框（度），超界回填 */
    private float currentNavYaw() {
        if (etNavYaw != null) {
            try {
                float y = Float.parseFloat(etNavYaw.getText().toString().trim());
                float n = normalizeYaw(y);
                if (n != y) etNavYaw.setText(String.format(Locale.US, "%.0f", n));
                navYaw = n;
            } catch (NumberFormatException ignored) {
                etNavYaw.setText(String.format(Locale.US, "%.0f", navYaw));
            }
        }
        return navYaw;
    }

    private void changeYaw(float delta) {
        navYaw = normalizeYaw(navYaw + delta);
        etNavYaw.setText(String.format(Locale.US, "%.0f", navYaw));
        if (hasTempPoint) updateTempPointRender();
    }

    /** 飞机定位：以当前 X/Y/Z/偏航数值向 lidar_localization 发布初始位姿（/initialpose） */
    private void sendAircraftInitialPose() {
        if (ros2 == null || !ros2.isOnline()) {
            toast("链路未连接，无法发送定位");
            return;
        }
        setTempPointFromInputs();
        float x = mapToMeters(tempX);
        float y = mapToMeters(tempY);
        float z = currentNavHeight();
        float yaw = currentNavYaw();
        String cmd = String.format(Locale.US, "POSE:INIT:%.2f,%.2f,%.1f,%.1f", x, y, z, yaw);
        ros2.callRobotCommand(cmd, (ok, msg) -> runOnUiThread(() -> {
            if (ok) {
                toast(String.format(Locale.US, "已发送初始定位：X %.1fm, Y %.1fm, 偏航 %.0f°", x, y, yaw));
            } else {
                toast("初始定位发送失败：" + msg);
            }
        }));
    }

    /** 自动高度：取实时遥测高度（pcl_pose > lio odom > PX4 NED），供现场建任务使用 */
    private float autoAltitude() {
        Telemetry t = latestTelemetry;
        if (t != null && !Float.isNaN(t.altitude) && !Float.isInfinite(t.altitude)) {
            return Math.max(RobotConfig.NAV_HEIGHT_MIN,
                    Math.min(RobotConfig.NAV_HEIGHT_MAX, t.altitude));
        }
        return RobotConfig.DEFAULT_TASK_HEIGHT_M;
    }

    /** 米 -> 地图归一化坐标 */
    private float metersToNorm(float m) {
        return m / (2f * RobotConfig.MAP_RANGE_M) + 0.5f;
    }

    private float clampNorm(float n) {
        return Math.max(0f, Math.min(1f, n));
    }

    private static String fmtM(float v) {
        return String.format(Locale.US, "%.1f", v);
    }

    private float parseInput(EditText et, float fallback) {
        try {
            return Float.parseFloat(et.getText().toString().trim());
        } catch (NumberFormatException e) {
            et.setText(fmtM(fallback));
            return fallback;
        }
    }

    /** 从 X/Y 输入框同步临时点位置并刷新地图渲染（步进 0.1m） */
    private void setTempPointFromInputs() {
        float mx = parseInput(etNavX, mapToMeters(tempX));
        float my = parseInput(etNavY, mapToMeters(tempY));
        tempX = clampNorm(metersToNorm(mx));
        tempY = clampNorm(metersToNorm(my));
        hasTempPoint = true;
        updateTempPointRender();
        etNavX.setText(fmtM(mapToMeters(tempX)));
        etNavY.setText(fmtM(mapToMeters(tempY)));
    }

    /** 步进按钮长按连发：ACTION_DOWN 立即执行一次，按住 400ms 后每 150ms 重复 */
    private void setupRepeatButton(View btn, Runnable action) {
        Handler h = new Handler(Looper.getMainLooper());
        Runnable[] rep = new Runnable[1];
        btn.setOnTouchListener((v, e) -> {
            int act = e.getActionMasked();
            if (act == MotionEvent.ACTION_DOWN) {
                action.run();
                rep[0] = new Runnable() {
                    @Override
                    public void run() {
                        action.run();
                        h.postDelayed(this, 150);
                    }
                };
                h.postDelayed(rep[0], 400);
                return true;
            }
            if (act == MotionEvent.ACTION_UP || act == MotionEvent.ACTION_CANCEL) {
                if (rep[0] != null) h.removeCallbacks(rep[0]);
                return true;
            }
            return false;
        });
    }

    private void sendGoto(float nx, float ny, float height, float yawDeg) {
        float x = mapToMeters(nx);
        float y = mapToMeters(ny);
        // 指点飞行走 robot_app_service 统一链路：NAV:GOTO → 复用已启动的 ego_planner →
        // /goal_pose_3d 持续推送目标点 → 到达后停规划交回控制权（导航服务保持运行）
        // 第 4 参数 d 为偏航角（弧度）
        String cmd = String.format(Locale.US, "NAV:GOTO:%.2f,%.2f,%.2f,%.4f",
                x, y, height, Math.toRadians(yawDeg));
        ros2.callRobotCommand(cmd, (ok, msg) -> runOnUiThread(() -> {
            if (ok) {
                toast(String.format(Locale.US, "已发送指点飞行：%.0fm, %.0fm, %.1fm, %.0f°",
                        x, y, height, yawDeg));
            } else {
                toast("指点飞行未受理：" + msg);
            }
        }));
    }

    private float mapToMeters(float n) {
        return (n - 0.5f) * 2f * RobotConfig.MAP_RANGE_M;
    }

    /** 服务状态码文案：0 已停止 1 运行中 2 启动中 3 停止中 */
    private static String serviceStateText(int code) {
        switch (code) {
            case 1: return "运行中";
            case 2: return "启动中…";
            case 3: return "停止中…";
            default: return "已停止";
        }
    }

    private static boolean isServiceActive(int code) {
        return code == 1 || code == 2;
    }

    private void toggleService(String unit) {
        int code = serviceCodes.containsKey(unit)
                ? serviceCodes.get(unit) : (Boolean.TRUE.equals(serviceRunning.get(unit)) ? 1 : 0);
        boolean running = isServiceActive(code);
        String action = running ? "stop" : "start";
        String label = unitLabel(unit);
        ros2.callRobotCommand("SERVICE:" + unit + ":" + action, (ok, msg) -> runOnUiThread(() -> {
            if (ok) {
                // 后端异步启停并立即受理，进度由 /robot_app/service_state（2 启动中 / 3 停止中）刷新
                toast(label + (running ? "：正在停止…" : "：正在启动…"));
            } else {
                toast(label + "操作失败：" + msg);
            }
        }));
    }

    private String unitLabel(String unit) {
        if (RobotConfig.UNIT_COLLECT.equals(unit)) return "采集服务";
        if (RobotConfig.UNIT_VIDEO.equals(unit)) return "图传服务";
        return "定位服务";
    }

    private void refreshServiceButtons() {
        applyService(btnSvcCollect, tvSvcCollectState,
                serviceCodes.containsKey(RobotConfig.UNIT_COLLECT)
                        ? serviceCodes.get(RobotConfig.UNIT_COLLECT)
                        : (Boolean.TRUE.equals(serviceRunning.get(RobotConfig.UNIT_COLLECT)) ? 1 : 0));
        applyService(btnSvcVideo, tvSvcVideoState,
                serviceCodes.containsKey(RobotConfig.UNIT_VIDEO)
                        ? serviceCodes.get(RobotConfig.UNIT_VIDEO)
                        : (Boolean.TRUE.equals(serviceRunning.get(RobotConfig.UNIT_VIDEO)) ? 1 : 0));
        applyService(btnSvcLocate, tvSvcLocateState,
                serviceCodes.containsKey(RobotConfig.UNIT_LOCATE)
                        ? serviceCodes.get(RobotConfig.UNIT_LOCATE)
                        : (Boolean.TRUE.equals(serviceRunning.get(RobotConfig.UNIT_LOCATE)) ? 1 : 0));
        refreshTeleServiceStatus();
    }

    /** 刷新遥测头部导航/建图服务状态（底部状态行已移除，状态统一在右上角显示） */
    private void refreshTeleServiceStatus() {
        int ego = simMode ? 1 : (serviceCodes.containsKey("ego_planner")
                ? serviceCodes.get("ego_planner")
                : (Boolean.TRUE.equals(serviceRunning.get("ego_planner")) ? 1 : 0));
        refreshTeleNavToggle(ego);
    }

    /** 建图服务（build_map_drone）状态码 */
    private int teleBuildCode() {
        return serviceCodes.containsKey(RobotConfig.UNIT_COLLECT)
                ? serviceCodes.get(RobotConfig.UNIT_COLLECT)
                : (Boolean.TRUE.equals(serviceRunning.get(RobotConfig.UNIT_COLLECT)) ? 1 : 0);
    }

    /** 遥测头部导航服务启停按钮状态：全局仅允许在 disarm（未解锁）状态下操作 */
    private void refreshTeleNavToggle(int egoCode) {
        if (tvTeleNavState == null || btnTeleNavToggle == null) return;
        int buildCode = teleBuildCode();
        boolean building = buildCode == 1;
        boolean buildPending = buildCode == 2 || buildCode == 3;
        if (simMode) {
            tvTeleNavState.setText(building ? "建图运行中" : "导航运行中");
            tvTeleNavState.setTextColor(0xFF53E08A);
            btnTeleNavToggle.setText("仿真常驻");
            btnTeleNavToggle.setBackgroundResource(R.drawable.bg_btn_primary);
            btnTeleNavToggle.setEnabled(false);
            btnTeleNavToggle.setAlpha(0.45f);
            return;
        }
        boolean busy = teleNavBusy || egoCode == 2 || egoCode == 3;
        // 运行中仅认 code==1；code==2 为 systemd 已起但话题/定位未就绪，仍属启动中
        boolean running = egoCode == 1;
        boolean pending = egoCode == 2 || egoCode == 3;
        boolean disarmed = isDisarmed();
        boolean enabled = !busy && disarmed;
        String navText = building ? "建图运行中"
                : (buildPending ? "建图" + serviceStateText(buildCode)
                : (running ? "导航运行中"
                : (pending ? "导航" + serviceStateText(egoCode) : "导航已停止")));
        tvTeleNavState.setText(navText);
        tvTeleNavState.setTextColor((building || running) ? 0xFF53E08A
                : ((buildPending || pending) ? 0xFFF5B942 : 0xFF98A2B3));
        btnTeleNavToggle.setText(busy ? serviceStateText(egoCode) : (running ? "停止导航" : "启动导航"));
        btnTeleNavToggle.setBackgroundResource(running ? R.drawable.bg_btn_primary : R.drawable.bg_btn_dark);
        btnTeleNavToggle.setEnabled(enabled);
        btnTeleNavToggle.setAlpha(enabled ? 1f : 0.45f);
    }

    /** 是否处于未解锁（disarm）状态；遥测未到达时按不可操作处理 */
    private boolean isDisarmed() {
        return latestTelemetry != null && !latestTelemetry.armed;
    }

    /** 遥测头部导航服务启停切换 */
    private void toggleTeleNavService() {
        if (simMode) {
            toast("仿真环境导航常驻运行，不可启停");
            return;
        }
        if (teleNavBusy) return;
        if (!isDisarmed()) {
            toast("仅允许在未解锁(disarm)状态下启停导航");
            return;
        }
        if (ros2 == null || !ros2.isOnline()) {
            toast("链路未连接，无法控制导航服务");
            return;
        }
        int ego = serviceCodes.containsKey("ego_planner")
                ? serviceCodes.get("ego_planner")
                : (Boolean.TRUE.equals(serviceRunning.get("ego_planner")) ? 1 : 0);
        final boolean target = !isServiceActive(ego);
        teleNavBusy = true;
        refreshTeleNavToggle(target ? 2 : 3);
        ros2.callRobotCommand("SERVICE:ego_planner:" + (target ? "start" : "stop"), (ok, msg) ->
                runOnUiThread(() -> {
                    teleNavBusy = false;
                    if (!ok) {
                        toast((target ? "启动" : "停止") + "导航失败：" + msg);
                    } else {
                        if (!target) clearEgoRouteOnViews();
                        toast(target ? "正在启动导航服务…" : "正在停止导航服务…");
                    }
                    refreshTeleServiceStatus();
                }));
    }

    private void applyService(View button, TextView state, int code) {
        boolean busy = code == 2 || code == 3;
        boolean on = isServiceActive(code);
        state.setText(busy ? "● " + serviceStateText(code) : (on ? "● 运行中" : "● 已停止"));
        state.setTextColor(on ? 0xE6FFFFFF : 0xFFD0D5DD);
        button.setBackgroundResource(on ? R.drawable.bg_btn_primary : R.drawable.bg_btn_dark);
    }
    /* ---------------- 任务页 ---------------- */

    private void setupTaskPage() {
        findViewById(R.id.btn_quick_task).setOnClickListener(v -> showQuickTaskDialog());
        filterAll.setOnClickListener(v -> setTaskFilter(null));
        filterPending.setOnClickListener(v -> setTaskFilter("待执行"));
        filterWaitUpload.setOnClickListener(v -> setTaskFilter("待上传"));
        filterRunning.setOnClickListener(v -> setTaskFilter("执行中"));
        filterDone.setOnClickListener(v -> setTaskFilter("已完成"));
        filterError.setOnClickListener(v -> setTaskFilter("异常"));

        btnTaskStart.setOnClickListener(v -> startSelectedTask());
        btnTaskStop.setOnClickListener(v -> stopSelectedTask());
        findViewById(R.id.btn_task_detail).setOnClickListener(v -> {
            if (selectedTask == null) {
                toast("请先选择任务");
                return;
            }
            if (selectedTask.buildMap) {
                chooseLocalMapForTask(selectedTask.id, selectedTask.name);
            } else {
                showExec(selectedTask);
            }
        });
        btnTaskDelete.setOnClickListener(v -> confirmDeleteTask());

        btnExecTabMap.setOnClickListener(v -> showExecTab(TAB_MAP));
        btnExecTabLog.setOnClickListener(v -> showExecTab(TAB_LOG));
        btnExecExport.setOnClickListener(v -> {
            if (execTask == null) {
                toast("请先选择任务");
                return;
            }
            String id = execTask.id == null ? "task" : execTask.id.replaceAll("[^0-9A-Za-z_-]", "_");
            exportWaypointsJson(execTask.points, "task_" + id);
        });
        findViewById(R.id.btn_exec_cloud_refresh).setOnClickListener(v -> redrawRealtimeClouds());
        btnExecPause.setOnClickListener(v -> toggleExecPause());
        btnExecStop.setOnClickListener(v -> stopExecTask());
        btnExecClose.setOnClickListener(v -> hideExec());
    }
    private void setupAdapters() {
        taskAdapter = new TaskAdapter();
        taskAdapter.setOnTaskClickListener(this::selectTask);
        taskList.setLayoutManager(new LinearLayoutManager(this));
        taskList.setAdapter(taskAdapter);

        dateTreeAdapter = new DateTreeAdapter();
        dateTreeAdapter.setOnDateSelectedListener(date -> {
            mediaDateFilter = date;
            selectedCloud = null;
            refreshMedia();
            clearMediaPreview();
        });
        dateTree.setLayoutManager(new LinearLayoutManager(this));
        dateTree.setAdapter(dateTreeAdapter);

        mediaAdapter = new MediaAdapter();
        mediaAdapter.setOnMediaClickListener(this::selectCloud);
        mediaGrid.setLayoutManager(new GridLayoutManager(this, 1));
        mediaGrid.setAdapter(mediaAdapter);
    }

    private void setupMediaPage() {
        findViewById(R.id.btn_media_detail).setOnClickListener(v -> showCloudDetail());

        findViewById(R.id.btn_media_delete).setOnClickListener(v -> confirmDeleteCloud());

        findViewById(R.id.btn_media_refresh).setOnClickListener(v -> {
            lastCloudsLoadMs = 0L;
            loadCloudsFromDevice(true);
            refreshMedia();
            toast("已刷新采集数据");
        });
    }

    private void setTaskFilter(String status) {
        taskFilter = status;
        refreshFilters();
        refreshTasks();
    }

    private void refreshFilters() {
        filterAll.setText("全部 " + store.tasks.size());
        filterPending.setText("待执行 " + store.countTasks("待执行"));
        filterWaitUpload.setText("待上传 " + store.countTasks("待上传"));
        filterRunning.setText("执行中 " + store.countTasks("执行中"));
        filterDone.setText("已完成 " + store.countTasks("已完成"));
        filterError.setText("异常 " + store.countTasks("异常"));
        setFilterChip(filterAll, taskFilter == null);
        setFilterChip(filterPending, "待执行".equals(taskFilter));
        setFilterChip(filterWaitUpload, "待上传".equals(taskFilter));
        setFilterChip(filterRunning, "执行中".equals(taskFilter));
        setFilterChip(filterDone, "已完成".equals(taskFilter));
        setFilterChip(filterError, "异常".equals(taskFilter));
    }

    private void setFilterChip(TextView v, boolean selected) {
        v.setBackgroundResource(selected ? R.drawable.bg_btn_primary : R.drawable.bg_btn_white);
        v.setTextColor(selected ? Color.WHITE : 0xFF475467);
    }
    private void refreshTasks() {
        filteredTasks.clear();
        for (TaskItem t : store.tasks) {
            if (taskFilter == null || taskFilter.equals(t.status)) filteredTasks.add(t);
        }
        taskAdapter.submit(filteredTasks);
        if (selectedTask != null && filteredTasks.contains(selectedTask)) {
            taskAdapter.setSelectedId(selectedTask.id);
            bindTaskDetail(selectedTask);
        } else if (!filteredTasks.isEmpty() && selectedTask == null) {
            selectTask(filteredTasks.get(0));
        } else {
            selectedTask = null;
            taskAdapter.setSelectedId(null);
            taskCard.setVisibility(View.GONE);
            taskEmpty.setVisibility(View.VISIBLE);
        }
    }

    private void selectTask(TaskItem t) {
        selectedTask = t;
        if (t == null) {
            taskCard.setVisibility(View.GONE);
            taskEmpty.setVisibility(View.VISIBLE);
            return;
        }
        taskEmpty.setVisibility(View.GONE);
        taskCard.setVisibility(View.VISIBLE);
        taskAdapter.setSelectedId(t.id);
        bindTaskDetail(t);
    }

    private void bindTaskDetail(TaskItem t) {
        if (t == null) return;
        detailName.setText(t.name);
        detailStatus.setText(t.status);
        applyBadge(detailStatus, t.status);
        String sourceLine = "";
        if (t.platform) {
            sourceLine = t.buildMap ? "\n来源：平台下发建图（选择本地已建地图上传）"
                    : "\n来源：平台下发（可离线执行/停止）";
        }
        detailInfo.setText("任务编号：" + t.id
                + "\n类型：" + t.type
                + "\n方案：" + t.scheme
                + sourceLine
                + "\n创建时间：" + t.createdAt);

        if (t.buildMap && t.points.isEmpty()) {
            detailPoints.setText("平台建图任务：先在本地建图，再点击「本地上传」选择本地已建地图上传到该任务号（同一地图可用于多个任务号）");
            detailPoints.setVisibility(View.VISIBLE);
        } else {
            // 只显示航点数量，不逐点铺开，避免任务点较多时把下方操作按钮推出可视区域
            detailPoints.setText("航点数量：" + t.totalPoints() + " 个"
                    + (t.totalPoints() > 0 ? "（已完成 " + t.donePoints() + "/" + t.totalPoints() + "）" : ""));
            detailPoints.setVisibility(View.VISIBLE);
        }

        boolean running = "执行中".equals(t.status);
        if (t.buildMap) {
            // 平台建图任务：第一个按钮进入本地建图，第二个按钮选择本地地图上传
            btnTaskStart.setText(running ? "执行中" : "离线建图");
            btnTaskStart.setVisibility(running ? View.GONE : View.VISIBLE);
            btnTaskStop.setVisibility(running ? View.VISIBLE : View.GONE);
            if (btnTaskDelete != null) btnTaskDelete.setVisibility(running ? View.GONE : View.VISIBLE);
            TextView btnDetail = findViewById(R.id.btn_task_detail);
            if (btnDetail != null) btnDetail.setText("本地上传");
            String hint = "平台建图任务：先在本地建图，再点击「本地上传」选择本地地图上传到该任务号";
            if ("已完成".equals(t.status)) hint = "地图已上传平台，可再次点击「本地上传」重新上传覆盖";
            else if ("待上传".equals(t.status)) hint = "待上传：点击「本地上传」选择本地已建地图上传平台";
            detailHint.setText(hint);
            detailHint.setVisibility(View.VISIBLE);
        } else {
            TextView btnDetail = findViewById(R.id.btn_task_detail);
            if (btnDetail != null) btnDetail.setText("查看详情");
            // 平台下发巡航任务与本地任务一致：App 可离线执行和停止（联网时平台仍可下发/同步）
            btnTaskStart.setText("开始任务");
            boolean abnormal = "异常".equals(t.status);
            btnTaskStart.setVisibility(running ? View.GONE : View.VISIBLE);
            // 异常任务可能机载仍在执行（如航点重试/未起飞等待），必须保留「终止」入口
            btnTaskStop.setVisibility((running || abnormal) ? View.VISIBLE : View.GONE);
            // 执行中/异常时禁止删除，避免机载仍在执行而 App 丢失记录
            if (btnTaskDelete != null) {
                btnTaskDelete.setVisibility((!running && !abnormal) ? View.VISIBLE : View.GONE);
            }
            if (abnormal) {
                detailHint.setText("任务状态异常：如机载仍在执行，可点击「终止」下发停止");
                detailHint.setVisibility(View.VISIBLE);
            } else if (t.platform) {
                detailHint.setText(t.buildMap
                        ? "平台建图任务：选择本地已建地图上传（可多任务共用）"
                        : "平台下发任务：可离线在 App 执行与停止");
                detailHint.setVisibility(View.VISIBLE);
            } else {
                detailHint.setVisibility(View.GONE);
            }
        }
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
        } else if ("待上传".equals(status)) {
            bg = R.drawable.bg_badge_orange;
            color = 0xFFB54708;
        }
        tv.setBackgroundResource(bg);
        tv.setTextColor(color);
    }

    /** 平台建图任务的「离线建图」：跳转到地图管理页发起本地建图 */
    private void openLocalBuildForTask() {
        showPage(PAGE_MAPS);
        syncMapBuildStateFromDevice();
        String name = etMapName == null || etMapName.getText() == null
                ? "" : etMapName.getText().toString().trim();
        if (!name.isEmpty()) {
            startMapBuild();
        } else {
            toast("请在地图管理填写地图名称并点击“开始建图”，建好后回到任务详情点“本地上传”");
        }
    }

    private void startSelectedTask() {
        if (selectedTask == null) return;
        if (selectedTask.buildMap) {
            if (!online) {
                detailHint.setText("设备未连接，无法发起本地建图");
                detailHint.setVisibility(View.VISIBLE);
                return;
            }
            openLocalBuildForTask();
            return;
        }
        if (!online) {
            detailHint.setText("设备未连接，无法执行任务");
            detailHint.setVisibility(View.VISIBLE);
            return;
        }
        if (selectedTask.points.isEmpty()) {
            detailHint.setText("任务无航点，无法执行");
            detailHint.setVisibility(View.VISIBLE);
            return;
        }
        final TaskItem task = selectedTask;
        task.status = "执行中";
        task.paused = false;
        for (TaskItem.Point p : task.points) p.done = false;
        execStarting = !task.buildMap;
        execStartingMsg = execStarting ? "正在启动导航服务 ego_planner…" : "";
        enterAutoForTask();
        // 独立于平台：仅通过机载 robot_app_service 启动本地任务，跑完仅机载本地归档
        ros2.callRobotCommand("TASK:EXEC:" + buildTaskExecJson(task), (ok, msg) -> runOnUiThread(() -> {
            if (ok) {
                toast("任务已开始：" + task.name);
                return;
            }
            // 启动失败：回滚状态、模式和详情覆盖层，避免界面显示“执行中”而机载未执行
            if ("执行中".equals(task.status)) {
                task.status = "待执行";
                task.paused = false;
                if (task == selectedTask) {
                    hideExec();
                    // 静默恢复手动，避免复用任务结束提示语
                    if (autoByTask) {
                        autoByTask = false;
                        if (autoMode) applyAutoMode(false, true);
                    }
                    refreshFilters();
                    refreshTasks();
                    detailHint.setText("任务启动失败：" + msg);
                    detailHint.setVisibility(View.VISIBLE);
                }
            }
            toast("任务启动失败：" + msg);
        }));
        refreshFilters();
        refreshTasks();
        showExec(task);
        showTaskWaypointsOnCloud(task);
    }

    /**
     * 组装 robot_app_service 巡航指令 TASK:EXEC:<json>。
     * 航点为地图归一化坐标 0~1，转换为 ENU 米（z=高度米，d=偏航角弧度）。
     */
    private static String buildTaskExecJson(TaskItem t) {
        try {
            JSONObject o = new JSONObject();
            o.put("taskId", t.id);
            o.put("defaultSpeed", 2.0);
            JSONArray ps = new JSONArray();
            int idx = 0;
            for (TaskItem.Point p : t.points) {
                idx++;
                JSONObject po = new JSONObject();
                po.put("index", idx);
                po.put("x", (p.x - 0.5f) * 2f * RobotConfig.MAP_RANGE_M);
                po.put("y", (p.y - 0.5f) * 2f * RobotConfig.MAP_RANGE_M);
                po.put("z", p.height > 0 ? p.height : RobotConfig.TAKEOFF_HEIGHT_M);
                po.put("d", Math.toRadians(p.w));
                po.put("speed", p.speed > 0f ? p.speed : 2.0f);
                po.put("key", p.key);
                if (p.endActions != null && p.endActions.length() > 0) {
                    po.put("endActions", new JSONArray(p.endActions.toString()));
                }
                ps.put(po);
            }
            o.put("points", ps);
            return o.toString();
        } catch (Exception e) {
            return "";
        }
    }

    private void stopSelectedTask() {
        if (selectedTask == null) return;
        // 用户主动停止：状态回落为待执行，而不是与故障混淆的“异常”
        if (selectedTask.buildMap) {
            ros2.callRobotCommand("MAP:STOP", null);
            selectedTask.status = "待执行";
            selectedTask.paused = false;
            refreshFilters();
            refreshTasks();
            leaveAutoAfterTask();
            toast("建图任务已停止");
            return;
        }
        ros2.callRobotCommand("TASK:STOP", null);
        selectedTask.status = "待执行";
        selectedTask.paused = false;
        refreshFilters();
        refreshTasks();
        leaveAutoAfterTask();
        toast("任务已停止");
    }

    private void confirmDeleteTask() {
        if (selectedTask == null) return;
        final TaskItem target = selectedTask;
        if (target.platform) {
            // 平台下发任务也允许在 App 删除（机载记入隐藏列表，下一次 LOAD 不会重新出现）
            detailHint.setVisibility(View.GONE);
        }
        if ("执行中".equals(target.status)) {
            toast("任务执行中，请先停止再删除");
            return;
        }
        // 删除确认弹窗：白底卡片风格（与任务列表卡片一致）
        LinearLayout c = new LinearLayout(this);
        c.setOrientation(LinearLayout.VERTICAL);
        c.setBackgroundResource(R.drawable.bg_card_white);
        c.setPadding(dp(18), dp(18), dp(18), dp(18));
        TextView t = new TextView(this);
        t.setText("删除任务");
        t.setTextColor(0xFF101828);
        t.setTextSize(19.5f);
        t.setTypeface(null, android.graphics.Typeface.BOLD);
        c.addView(t);
        TextView m = new TextView(this);
        m.setText("确定删除「" + target.name + "」？");
        m.setTextColor(0xFF475467);
        m.setTextSize(17f);
        LinearLayout.LayoutParams mp = new LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT);
        mp.topMargin = dp(12);
        m.setLayoutParams(mp);
        c.addView(m);
        LinearLayout btnRow = new LinearLayout(this);
        btnRow.setOrientation(LinearLayout.HORIZONTAL);
        LinearLayout.LayoutParams brp = new LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT);
        brp.topMargin = dp(16);
        btnRow.setLayoutParams(brp);
        TextView btnCancel = new TextView(this);
        btnCancel.setText("取 消");
        btnCancel.setGravity(Gravity.CENTER);
        btnCancel.setTextColor(0xFF344054);
        btnCancel.setTextSize(17f);
        btnCancel.setBackgroundResource(R.drawable.bg_btn_white);
        btnCancel.setLayoutParams(new LinearLayout.LayoutParams(0, dp(48), 1f));
        TextView btnDel = new TextView(this);
        btnDel.setText("删 除");
        btnDel.setGravity(Gravity.CENTER);
        btnDel.setTextColor(0xFFD92D20);
        btnDel.setTextSize(17f);
        btnDel.setBackgroundResource(R.drawable.bg_btn_white);
        LinearLayout.LayoutParams dlp = new LinearLayout.LayoutParams(0, dp(48), 1f);
        dlp.setMarginStart(dp(12));
        btnDel.setLayoutParams(dlp);
        btnRow.addView(btnCancel);
        btnRow.addView(btnDel);
        c.addView(btnRow);
        confirmDialog = showScaledDialog(new AlertDialog.Builder(this).setView(c), 450);
        confirmDialog.setOnDismissListener(d -> confirmDialog = null);
        btnCancel.setOnClickListener(v -> {
            if (confirmDialog != null) confirmDialog.dismiss();
        });
        btnDel.setOnClickListener(v -> {
            if (confirmDialog != null) confirmDialog.dismiss();
            store.tasks.remove(target);
            selectedTask = null;
            refreshFilters();
            refreshTasks();
            // 同步机载 tasks.json（TASKS:DEL，按 id 删除）；离线时仅本机删除
            ros2.callRobotCommand("TASKS:DEL:" + target.id, (ok, msg) ->
                    runOnUiThread(() -> toast(ok ? "任务已删除"
                            : "任务已删除（本机暂存），同步机载失败")));
        });
    }

    /** 系统对话框默认宽度偏小，按 960×540dp 设计基准显式指定宽度。 */
    private AlertDialog showScaledDialog(AlertDialog.Builder builder, int widthDp) {
        AlertDialog dialog = builder.create();
        dialog.show();
        Window window = dialog.getWindow();
        if (window != null) {
            int widthPx = (int) TypedValue.applyDimension(TypedValue.COMPLEX_UNIT_DIP, widthDp,
                    getResources().getDisplayMetrics());
            window.setLayout(widthPx, ViewGroup.LayoutParams.WRAP_CONTENT);
        }
        return dialog;
    }

    /** 现场建任务：左侧点云地图取点（与点云页同一份点云数据）+ 右侧航点明细（X/Y/Z 可编辑），
     *  支持取消 / 仅保存 / 记录当前位置。 */
    private void showQuickTaskDialog() {
        View content = quickOverlay;

        final TextView tvCount = content.findViewById(R.id.tv_qt_count);
        final TextView btnImport = content.findViewById(R.id.btn_qt_import);
        final TextView btnClear = content.findViewById(R.id.btn_qt_clear);
        final TextView btnCancel = content.findViewById(R.id.btn_qt_cancel);
        final TextView btnSave = content.findViewById(R.id.btn_qt_save);
        final LinearLayout llPoints = content.findViewById(R.id.ll_qt_points);
        final TextView tvEmpty = content.findViewById(R.id.tv_qt_empty);
        final PointCloudMapView map = content.findViewById(R.id.qt_map);
        quickTvX = content.findViewById(R.id.tv_qt_x);
        quickTvY = content.findViewById(R.id.tv_qt_y);
        quickTvZ = content.findViewById(R.id.tv_qt_z);
        quickTvW = content.findViewById(R.id.tv_qt_w);
        quickTvW.setOnClickListener(v -> showHeadingInputDialog());
        quickCoordPanel = content.findViewById(R.id.ll_qt_panel);

        // 左侧与点云页共用同一份 /robot_app/pcd_map 点云数据；地图未加载完成时
        // 显示等待文案，分块进度与收齐由 onPcdMapProgress / onPcdMapLoaded 转发到本地图
        quickTaskMap = map;
        quickRecordBtn = content.findViewById(R.id.btn_qt_record);
        quickLocStatus = content.findViewById(R.id.tv_qt_loc);
        quickRecordBtn.setOnClickListener(v -> recordQuickCurrentPosition());
        quickEgoBtn = content.findViewById(R.id.btn_qt_ego);
        quickEgoStatus = content.findViewById(R.id.tv_qt_ego_status);
        quickEgoProgress = content.findViewById(R.id.pb_qt_ego);
        quickEgoRunning = false;
        quickEgoBusy = false;
        quickEgoBtn.setOnClickListener(v -> toggleQuickEgoPlanner());
        refreshQuickEgoStatus();
        map.setViewMode(2); // 现场建任务点云默认机头朝上（跟随设备）
        map.setShowTf(false);
        map.setPickMode(true);
        map.setPadMarker(true);
        map.setOnPointPickListener((x, y, yaw) -> {
            quickPicked.add(new TaskItem.Point(String.format(Locale.US, "P-%02d",
                    quickPicked.size() + 1), false, x, y, autoAltitude(),
                    Float.isNaN(yaw) ? 0f : normalizeDeg(yaw)));
            quickSelected = quickPicked.size() - 1; // 新增航点自动选中，便于 X/Y/Z 微调
            syncPickedToMap();
            refreshQuickSelection();
        });
        applyQuickTaskTelemetry(latestTelemetry);
        if (lastPcdCloud != null) {
            map.setCloud(lastPcdCloud, lastPcdCount);
            if (cloudMap != null && cloudMap.hasCloud()) {
                if (cloudMap.isZClipActive()) map.setZRange(cloudMap.getClipLo(), cloudMap.getClipHi());
                else map.resetZRange();
            }
        }
        // 不显示无人机当前位置标记与库区/厂区/粮仓等标注，仅渲染点云与已选航点
        syncPickedToMap();

        quickRefresh = () -> {
            boolean has = !quickPicked.isEmpty();
            if (quickSelected >= quickPicked.size()) quickSelected = quickPicked.size() - 1;
            if (quickPicked.isEmpty()) quickSelected = -1;
            tvCount.setText(String.valueOf(quickPicked.size()));
            btnSave.setEnabled(has);
            btnSave.setAlpha(has ? 1f : 0.5f);
            tvEmpty.setVisibility(has ? View.GONE : View.VISIBLE);
            llPoints.removeAllViews();
            int pad = (int) TypedValue.applyDimension(TypedValue.COMPLEX_UNIT_DIP, 6,
                    getResources().getDisplayMetrics());
            for (int i = 0; i < quickPicked.size(); i++) {
                final int idx = i;
                TaskItem.Point p = quickPicked.get(i);
                LinearLayout row = new LinearLayout(this);
                row.setOrientation(LinearLayout.HORIZONTAL);
                row.setGravity(android.view.Gravity.CENTER_VERTICAL);
                row.setPadding(pad, pad, pad, pad);
                // 点中行 = 选中该航点，左下角 X/Y/Z 步进按钮随之编辑该航点
                row.setSelected(idx == quickSelected);
                row.setBackgroundResource(idx == quickSelected
                        ? R.drawable.bg_badge_gray : R.drawable.bg_item);
                row.setOnClickListener(v -> {
                    quickSelected = idx;
                    refreshQuickSelection();
                    quickRefresh.run();
                });

                TextView name = new TextView(this);
                name.setText(p.name);
                name.setTextColor(0xFF101828);
                name.setTextSize(TypedValue.COMPLEX_UNIT_SP, 18);
                name.getPaint().setFakeBoldText(true);
                TextView info = new TextView(this);
                info.setText(String.format(Locale.US, "X %.1f · Y %.1f · Z %.1f · W %.1f°",
                        mapToMeters(p.x), mapToMeters(p.y), p.height, p.w));
                info.setTextColor(idx == quickSelected ? 0xFF101828 : 0xFF667085);
                info.setTextSize(TypedValue.COMPLEX_UNIT_SP, 16.5f);
                LinearLayout.LayoutParams ip = new LinearLayout.LayoutParams(0,
                        ViewGroup.LayoutParams.WRAP_CONTENT, 1f);
                ip.leftMargin = pad * 2;
                info.setLayoutParams(ip);

                TextView del = new TextView(this);
                del.setText("✕");
                del.setTextColor(0xFFB42318);
                del.setTextSize(TypedValue.COMPLEX_UNIT_SP, 18);
                del.setPadding(pad * 2, 0, pad, 0);
                del.setOnClickListener(v -> {
                    if (idx < quickSelected) quickSelected--;
                    else if (idx == quickSelected) quickSelected = -1;
                    quickPicked.remove(idx);
                    syncPickedToMap();
                    refreshQuickSelection();
                });

                row.addView(name);
                row.addView(info);
                row.addView(del);
                llPoints.addView(row);
            }
            updateQuickSteppers();
        };
        quickRefresh.run();

        btnClear.setOnClickListener(v -> {
            quickPicked.clear();
            quickSelected = -1;
            syncPickedToMap();
            refreshQuickSelection();
        });
        btnImport.setOnClickListener(v -> quickImportLauncher.launch(new String[]{"*/*"}));

        // 选中航点 X/Y/Z 微调：−/+ 步进 0.1m（支持长按连发）
        setupRepeatButton(content.findViewById(R.id.btn_qt_x_dec),
                () -> adjustSelectedCoord(AXIS_X, -COORD_STEP_M));
        setupRepeatButton(content.findViewById(R.id.btn_qt_x_inc),
                () -> adjustSelectedCoord(AXIS_X, COORD_STEP_M));
        setupRepeatButton(content.findViewById(R.id.btn_qt_y_dec),
                () -> adjustSelectedCoord(AXIS_Y, -COORD_STEP_M));
        setupRepeatButton(content.findViewById(R.id.btn_qt_y_inc),
                () -> adjustSelectedCoord(AXIS_Y, COORD_STEP_M));
        setupRepeatButton(content.findViewById(R.id.btn_qt_z_dec),
                () -> adjustSelectedCoord(AXIS_Z, -COORD_STEP_M));
        setupRepeatButton(content.findViewById(R.id.btn_qt_z_inc),
                () -> adjustSelectedCoord(AXIS_Z, COORD_STEP_M));
        // 选中航点航向 W 滑动条：-180~180，0.1° 精度，拖动即时刷新地图航点朝向
        quickSeekW = content.findViewById(R.id.sb_qt_w);
        quickSeekW.setOnSeekBarChangeListener(new SeekBar.OnSeekBarChangeListener() {
            @Override
            public void onProgressChanged(SeekBar seekBar, int progress, boolean fromUser) {
                if (!fromUser || quickSelected < 0 || quickSelected >= quickPicked.size()) return;
                TaskItem.Point p = quickPicked.get(quickSelected);
                p.w = progress / 10f - 180f;
                if (quickTvW != null) quickTvW.setText(String.format(Locale.US, "%.1f°", p.w));
                syncPickedToMap();
            }

            @Override
            public void onStartTrackingTouch(SeekBar seekBar) {
            }

            @Override
            public void onStopTrackingTouch(SeekBar seekBar) {
                // 拖动结束重建航点明细，刷新明细中的 W 值
                if (quickRefresh != null) quickRefresh.run();
            }
        });

        btnCancel.setOnClickListener(v -> hideQuickTask());

        btnSave.setOnClickListener(v -> {
            if (quickPicked.isEmpty()) {
                toast("请先在地图上添加至少 1 个航点");
                return;
            }
            float defHeight = autoAltitude();
            TaskItem task = createQuickTask(quickPicked, defHeight);
            hideQuickTask();
            saveQuickTaskToService(task);
        });
        quickOverlay.setVisibility(View.VISIBLE);
    }

    /** 关闭现场建任务覆盖层并释放状态（与任务执行详情 hideExec 对应） */
    private void hideQuickTask() {
        quickOverlay.setVisibility(View.GONE);
        quickTaskMap = null;
        quickPicked.clear();
        quickSelected = -1;
        quickRefresh = null;
        quickTvX = null;
        quickTvY = null;
        quickTvZ = null;
        quickTvW = null;
        quickSeekW = null;
        quickCoordPanel = null;
        quickRecordBtn = null;
        quickLocStatus = null;
        quickEgoBtn = null;
        quickEgoStatus = null;
        quickEgoProgress = null;
        quickEgoBusy = false;
    }

    /** 刷新现场建任务页 ego_planner 服务状态 */
    private void refreshQuickEgoStatus() {
        if (quickEgoBtn == null && quickEgoStatus == null) return;
        if (simMode) {
            applyQuickEgoUi(1, "运行中（仿真常驻）");
            return;
        }
        if (ros2 == null || !ros2.isOnline()) {
            applyQuickEgoUi(0, "未连接");
            return;
        }
        if (quickEgoStatus != null) quickEgoStatus.setText("ego_planner: 查询中…");
        ros2.callRobotCommand("SERVICE:ego_planner:status", (ok, msg) -> runOnUiThread(() -> {
            if (quickEgoBtn == null && quickEgoStatus == null) return;
            if (!ok) {
                applyQuickEgoUi(0, "查询失败");
                return;
            }
            int state = 0;
            if (msg != null) {
                if (msg.contains("启动中")) state = 2;
                else if (msg.contains("停止中")) state = 3;
                else if (msg.contains("运行中")) state = 1;
            }
            applyQuickEgoUi(state, msg);
        }));
    }

    /** 刷新现场建任务页 ego_planner UI（state 0停止 1运行 2启动中 3停止中） */
    private void applyQuickEgoUi(int state, String statusText) {
        if (simMode) {
            quickEgoRunning = true;
            if (quickEgoProgress != null) quickEgoProgress.setVisibility(View.GONE);
            if (quickEgoStatus != null) quickEgoStatus.setText("ego_planner: 运行中（仿真常驻）");
            if (quickEgoBtn != null) {
                quickEgoBtn.setText("常驻");
                quickEgoBtn.setEnabled(false);
                quickEgoBtn.setAlpha(0.45f);
            }
            return;
        }
        // 仅 code==1 视为运行中；code==2 启动中、code==3 停止中保持忙碌态
        quickEgoRunning = state == 1;
        if (quickEgoProgress != null) {
            quickEgoProgress.setVisibility(state == 2 || state == 3 ? View.VISIBLE : View.GONE);
        }
        if (quickEgoStatus != null) {
            quickEgoStatus.setText("ego_planner: "
                    + (statusText != null && !statusText.isEmpty() ? statusText : serviceStateText(state)));
        }
        if (quickEgoBtn != null) {
            quickEgoBtn.setText(state == 2 ? "启动中…" : (state == 3 ? "停止中…"
                    : (quickEgoRunning ? "停止" : "启动")));
            boolean canOp = !quickEgoBusy && isDisarmed() && state != 2 && state != 3;
            quickEgoBtn.setEnabled(canOp);
            quickEgoBtn.setAlpha(canOp ? 1f : 0.45f);
        }
    }

    /** 现场建任务页右上角开关：启动/停止 ego_planner，接收 /pcl_pose 后即可实时位置打点 */
    private void toggleQuickEgoPlanner() {
        if (simMode) {
            toast("仿真环境导航常驻运行，不可启停");
            return;
        }
        if (quickEgoBusy) return;
        if (!isDisarmed()) {
            toast("仅允许在未解锁(disarm)状态下启停导航");
            return;
        }
        if (ros2 == null || !ros2.isOnline()) {
            toast("链路未连接，无法控制 ego_planner");
            return;
        }
        final boolean target = !quickEgoRunning;
        quickEgoBusy = true;
        if (quickEgoProgress != null) quickEgoProgress.setVisibility(View.VISIBLE);
        if (quickEgoStatus != null) {
            quickEgoStatus.setText("ego_planner: " + (target ? "启动中…" : "停止中…"));
        }
        if (quickEgoBtn != null) {
            quickEgoBtn.setEnabled(false);
            quickEgoBtn.setAlpha(0.45f);
        }
        ros2.callRobotCommand("SERVICE:ego_planner:" + (target ? "start" : "stop"), (ok, msg) ->
                runOnUiThread(() -> {
                    quickEgoBusy = false;
                    if (quickEgoBtn == null && quickEgoStatus == null) return;
                    if (!ok) {
                        toast((target ? "启动" : "停止") + " ego_planner 失败：" + msg);
                        refreshQuickEgoStatus();
                        return;
                    }
                    // 后端异步启停，进度由 /robot_app/service_state（2 启动中 / 3 停止中）持续刷新
                    applyQuickEgoUi(target ? 2 : 3, target ? "启动中…" : "停止中…");
                    if (!target) clearEgoRouteOnViews();
                    toast(target ? "正在启动 ego_planner…" : "正在停止 ego_planner…");
                }));
    }

    /** 现场建任务：用 /pcl_pose（或 /lio/odom）刷新左侧地图飞机标记与定位状态 */
    private void applyQuickTaskTelemetry(Telemetry t) {
        if (quickTaskMap == null) return;
        boolean hasPcl = t != null && t.posSource == 1
                && !Float.isNaN(t.posX) && !Float.isNaN(t.posY);
        boolean hasLio = t != null && t.posSource == 2
                && !Float.isNaN(t.posX) && !Float.isNaN(t.posY);
        boolean valid = hasPcl || hasLio;
        if (valid) {
            quickTaskMap.setDevicePositionMeters(t.posX, t.posY, t.altitude, t.heading, "Uav");
        } else {
            quickTaskMap.setDevicePositionMeters(Float.NaN, Float.NaN, 0f, "Uav");
        }
        if (quickLocStatus != null) {
            if (hasPcl) {
                quickLocStatus.setText(String.format(Locale.US,
                        "定位: /pcl_pose · X %.2fm · Y %.2fm", t.posX, t.posY));
            } else if (hasLio) {
                quickLocStatus.setText(String.format(Locale.US,
                        "定位: /lio/odom · X %.2fm · Y %.2fm", t.posX, t.posY));
            } else {
                quickLocStatus.setText("定位未就绪：建图模式需 /lio/odom，导航模式需 /pcl_pose");
            }
        }
        if (quickRecordBtn != null) {
            quickRecordBtn.setEnabled(valid);
            quickRecordBtn.setAlpha(valid ? 1f : 0.45f);
        }
    }

    /** 现场建任务：记录飞机当前实时位置为航点（位置同建图打点，航向取实时 heading） */
    private void recordQuickCurrentPosition() {
        Telemetry t = latestTelemetry;
        boolean valid = t != null && t.timestampMs > 0
                && (t.posSource == 1 || t.posSource == 2)
                && !Float.isNaN(t.posX) && !Float.isNaN(t.posY);
        if (!valid) {
            toast("需要定位就绪（建图模式 /lio/odom，导航模式 /pcl_pose）后再记录当前位置");
            return;
        }
        float nx = metersToNorm(t.posX);
        float ny = metersToNorm(t.posY);
        if (nx < 0f || nx > 1f || ny < 0f || ny > 1f) {
            toast("无人机当前位置超出地图范围");
            return;
        }
        // 高度自动取实时高度（pcl_pose > lio odom > PX4 NED），不提供手动输入
        float h = autoAltitude();
        float w = normalizeDeg(t.heading);
        quickPicked.add(new TaskItem.Point(String.format(Locale.US, "P-%02d",
                quickPicked.size() + 1), false, nx, ny, h, w));
        quickSelected = quickPicked.size() - 1;
        syncPickedToMap();
        refreshQuickSelection();
        toast(String.format(Locale.US, "已记录当前位置 %s（X %.1fm · Y %.1fm · Z %.1fm · W %.0f°）",
                quickPicked.get(quickSelected).name, t.posX, t.posY, h, w));
    }
    /** 现场建任务落盘：任务列表同步机载（TASKS:SAVE）+ 任务 JSON 按点云 MD5 存为 <TASKS_DATA_DIR>/<md5>/task.json（TASK:SAVE） */
    private void saveQuickTaskToService(TaskItem task) {
        // 任务列表同步机载（tasks.json，任务管理页数据源）
        saveTaskToDevice(task, "任务已保存：" + task.name);
        // 任务 JSON 按点云 MD5 存为机载 <TASKS_DATA_DIR>/<md5>/task.json
        ros2.callRobotCommand("TASK:SAVE:" + task.toJson().toString(), (ok, msg) -> {
            if (!ok) {
                final String m = msg;
                runOnUiThread(() -> toast(m != null && !m.isEmpty()
                        ? m : "任务地图文件保存失败"));
            }
        });
    }

    /** 选中航点 X/Y/Z 微调：delta 单位米，X/Y 经米制坐标换算回归一化坐标存储，Z 限幅。 */
    private void adjustSelectedCoord(int axis, float delta) {
        if (quickSelected < 0 || quickSelected >= quickPicked.size()) {
            toast("请先在航点明细中点选一个航点");
            return;
        }
        TaskItem.Point p = quickPicked.get(quickSelected);
        if (axis == AXIS_Z) {
            p.height = Math.max(RobotConfig.NAV_HEIGHT_MIN,
                    Math.min(RobotConfig.NAV_HEIGHT_MAX, p.height + delta));
        } else {
            float m = mapToMeters(axis == AXIS_X ? p.x : p.y) + delta;
            float norm = clampNorm(metersToNorm(m));
            if (axis == AXIS_X) p.x = norm; else p.y = norm;
        }
        refreshQuickSelection(); // 重建列表 + 刷新步进值 + 同步地图航点/选中标记
    }

    /** 点击航向数值直接输入修改（范围 -180~180，非法输入不生效） */
    private void showHeadingInputDialog() {
        if (quickSelected < 0 || quickSelected >= quickPicked.size()) {
            toast("请先在航点明细中点选一个航点");
            return;
        }
        TaskItem.Point p = quickPicked.get(quickSelected);
        EditText et = new EditText(this);
        et.setInputType(InputType.TYPE_CLASS_NUMBER | InputType.TYPE_NUMBER_FLAG_DECIMAL
                | InputType.TYPE_NUMBER_FLAG_SIGNED);
        et.setText(String.format(Locale.US, "%.1f", p.w));
        et.setSelection(et.getText().length());
        new AlertDialog.Builder(this)
                .setTitle("航向角（°，范围 -180~180）")
                .setView(et)
                .setPositiveButton("确定", (d, w) -> {
                    try {
                        float v = Float.parseFloat(et.getText().toString().trim());
                        p.w = Math.max(-180f, Math.min(180f, v));
                        refreshQuickSelection();
                    } catch (NumberFormatException ignored) {
                        toast("请输入有效数值");
                    }
                })
                .setNegativeButton("取消", null)
                .show();
    }


    /** 刷新选中行渲染 + 左下角 X/Y/Z 步进值显示 */
    private void refreshQuickSelection() {
        if (quickRefresh != null) quickRefresh.run();
        if (quickTaskMap != null && quickSelected >= 0 && quickSelected < quickPicked.size()) {
            TaskItem.Point p = quickPicked.get(quickSelected);
            quickTaskMap.setTempPoint(p.x, p.y, p.height, p.w);
        } else if (quickTaskMap != null) {
            quickTaskMap.clearTempPoint();
        }
        // 重建全部航点三角标记（含航向角），保证 W 调整后地图朝向及时刷新
        syncPickedToMap();
    }

    /** 更新选中航点 X/Y/Z 步进面板：未选中航点时整个面板隐藏 */
    private void updateQuickSteppers() {
        boolean has = quickSelected >= 0 && quickSelected < quickPicked.size();
        if (quickCoordPanel != null) {
            quickCoordPanel.setVisibility(has ? View.VISIBLE : View.GONE);
        }
        TaskItem.Point p = has ? quickPicked.get(quickSelected) : null;
        if (quickTvX != null) {
            quickTvX.setText(has ? fmtM(mapToMeters(p.x)) : "—");
            quickTvY.setText(has ? fmtM(mapToMeters(p.y)) : "—");
            quickTvZ.setText(has ? fmtM(p.height) : "—");
            quickTvW.setText(has ? String.format(Locale.US, "%.1f°", p.w) : "—");
        }
        if (quickSeekW != null) {
            quickSeekW.setEnabled(has);
            if (has) {
                // 程序更新进度不触发 fromUser 回调，不会反向改写航向
                quickSeekW.setProgress((int) Math.round((p.w + 180f) * 10f));
            }
        }
    }

    private static final int AXIS_X = 0;
    private static final int AXIS_Y = 1;
    private static final int AXIS_Z = 2;


    /** 将现场建任务已选航点渲染到对话框左侧点云地图（名称 + 高度标签）。 */
    private void syncPickedToMap() {
        if (quickTaskMap == null) return;
        int n = quickPicked.size();
        float[] xs = new float[n];
        float[] ys = new float[n];
        float[] zs = new float[n];
        String[] labels = new String[n];
        float[] heads = new float[n];
        for (int i = 0; i < n; i++) {
            TaskItem.Point p = quickPicked.get(i);
            xs[i] = p.x;
            ys[i] = p.y;
            zs[i] = p.height;
            labels[i] = String.format(Locale.US, "%s %.1fm", p.name, p.height);
            heads[i] = p.w;
        }
        quickTaskMap.setWaypoints(xs, ys, labels, heads, zs);
    }

    /** 选择 Web 航点 JSON 文件后读取并导入（后台读文件，主线程应用到现场建任务） */
    private void onQuickImportUri(Uri uri) {
        if (uri == null || quickTaskMap == null) return;
        String fileName = uri.getLastPathSegment();
        Cursor c = null;
        try {
            c = getContentResolver().query(uri, new String[]{OpenableColumns.DISPLAY_NAME},
                    null, null, null);
            if (c != null && c.moveToFirst()) {
                String n = c.getString(0);
                if (n != null && !n.isEmpty()) fileName = n;
            }
        } catch (Exception ignored) {
        } finally {
            if (c != null) c.close();
        }
        final String displayName = fileName;
        new Thread(() -> {
            String text = null;
            String error = null;
            try (InputStream is = getContentResolver().openInputStream(uri)) {
                if (is == null) throw new IOException("无法打开文件");
                ByteArrayOutputStream bos = new ByteArrayOutputStream();
                byte[] buf = new byte[8192];
                int n, total = 0;
                while ((n = is.read(buf)) > 0) {
                    total += n;
                    if (total > 8 * 1024 * 1024) throw new IOException("文件过大（超过 8MB）");
                    bos.write(buf, 0, n);
                }
                text = new String(bos.toByteArray(), StandardCharsets.UTF_8);
            } catch (Exception e) {
                error = e.getMessage() != null ? e.getMessage() : e.toString();
            }
            final String content = text, err = error;
            runOnUiThread(() -> {
                if (destroyFlag || quickTaskMap == null) return;
                if (err != null) {
                    toast("导入失败：" + err);
                    return;
                }
                try {
                    importQuickWaypointsFromJson(content, displayName);
                } catch (Exception e) {
                    toast("导入失败：" + (e.getMessage() != null ? e.getMessage() : e.toString()));
                }
            });
        }, "waypoint-import").start();
    }

    /**
     * 解析 Web 导出的航点 JSON 并替换现场建任务航点列表。
     * 兼容：{waypoints:[...]} / 顶层数组 / {cruises:[...]} / {body:{cruises:[...]}}；
     * 坐标 x/y/z 为 ENU 米，方向键 d/yaw/heading 为弧度（缺失时按航线几何自动补方向），
     * 与 web/pcd.html 的 normalizeRouteData 规则保持一致。
     */
    private void importQuickWaypointsFromJson(String text, String fileName) throws Exception {
        String s = text == null ? "" : text.trim();
        if (s.startsWith("\uFEFF")) s = s.substring(1).trim();
        if (s.isEmpty()) throw new IllegalArgumentException("文件内容为空");
        Object parsed = new JSONTokener(s).nextValue();
        JSONArray raw;
        Double rootDefaultSpeed = null;
        Integer declaredCount = null;
        if (parsed instanceof JSONArray) {
            raw = (JSONArray) parsed;
        } else if (parsed instanceof JSONObject) {
            JSONObject root = (JSONObject) parsed;
            // 校验唯一 schema（uav_route.schema.json）识别字段：schema/version/frame/count/defaultSpeed
            if (root.has("schema") && !root.isNull("schema")
                    && !"uav.route".equals(root.optString("schema", ""))) {
                throw new IllegalArgumentException("不支持的 schema=" + root.optString("schema", ""));
            }
            if (root.has("version") && !root.isNull("version") && root.optInt("version", -1) != 1) {
                throw new IllegalArgumentException("不支持的 schema version=" + root.opt("version"));
            }
            if (root.has("frame") && !root.isNull("frame")
                    && !"map".equals(root.optString("frame", ""))) {
                throw new IllegalArgumentException("不支持的坐标系 frame=" + root.optString("frame", "") + "（仅支持 map）");
            }
            if (root.has("count") && !root.isNull("count")) {
                int c = root.optInt("count", -1);
                if (c < 0) throw new IllegalArgumentException("count 字段非法");
                declaredCount = c;
            }
            if (root.has("defaultSpeed") && !root.isNull("defaultSpeed")) {
                Double ds = optFinite(root, "defaultSpeed");
                if (ds == null || ds <= 0) throw new IllegalArgumentException("defaultSpeed 必须大于 0");
                rootDefaultSpeed = ds;
            }
            raw = root.optJSONArray("waypoints");
            if (raw == null) raw = root.optJSONArray("cruises");
            if (raw == null) {
                JSONObject body = root.optJSONObject("body");
                if (body != null) raw = body.optJSONArray("cruises");
            }
            if (raw == null) {
                throw new IllegalArgumentException("无法识别的航点 JSON（缺少 waypoints / cruises 数组）");
            }
            if (declaredCount != null && declaredCount != raw.length()) {
                throw new IllegalArgumentException("count=" + declaredCount + " 与实际航点数 " + raw.length() + " 不一致");
            }
        } else {
            throw new IllegalArgumentException("无法识别的航点 JSON");
        }

        double defaultSpd = rootDefaultSpeed == null ? 2.0 : rootDefaultSpeed;
        List<TaskItem.Point> pts = new ArrayList<>();
        List<Boolean> autoYaw = new ArrayList<>();
        int skipped = 0, clamped = 0;
        for (int i = 0; i < raw.length(); i++) {
            JSONObject item = raw.optJSONObject(i);
            if (item == null) {
                skipped++;
                continue;
            }
            JSONObject src = item.optJSONObject("pos");
            if (src == null) src = item;
            Double x = optFinite(src, "x");
            Double y = optFinite(src, "y");
            Double z = optFinite(src, "z");
            if (x == null || y == null || z == null) {
                skipped++;
                continue;
            }
            Double yawRad = null;
            for (String key : new String[]{"d", "yaw", "heading"}) {
                yawRad = optFinite(src, key);
                if (yawRad != null) break;
            }
            float nx = metersToNorm(x.floatValue());
            float ny = metersToNorm(y.floatValue());
            if (nx < 0f || nx > 1f || ny < 0f || ny > 1f) clamped++;
            float height = (float) Math.max(RobotConfig.NAV_HEIGHT_MIN,
                    Math.min(RobotConfig.NAV_HEIGHT_MAX, z));
            float w = yawRad == null ? 0f : normalizeDeg((float) Math.toDegrees(yawRad));
            TaskItem.Point np = new TaskItem.Point(String.format(Locale.US, "P-%02d", pts.size() + 1),
                    false, clampNorm(nx), clampNorm(ny), height, w);
            // 保留 Web 航线格式的 speed/key/endActions（缺失 speed 时用 root defaultSpeed）
            Double sp = optFinite(item, "speed");
            if (sp == null) sp = optFinite(src, "speed");
            np.speed = (float) ((sp != null && sp > 0) ? sp : defaultSpd);
            np.key = item.optBoolean("key", src.optBoolean("key", false));
            JSONArray ea = item.optJSONArray("endActions");
            if (ea == null) ea = src.optJSONArray("endActions");
            if (ea != null && ea.length() > 0) {
                try {
                    np.endActions = new JSONArray(ea.toString());
                } catch (Exception ignored) {
                }
            }
            pts.add(np);
            autoYaw.add(yawRad == null);
        }
        if (pts.isEmpty()) {
            toast("该 JSON 内没有有效航点");
            return;
        }
        // 无显式方向键的航点：按“上一航点 → 本航点”连线方向自动补航向
        int n = pts.size();
        for (int i = 0; i < n; i++) {
            if (!autoYaw.get(i)) continue;
            TaskItem.Point prev, cur;
            if (i > 0) {
                prev = pts.get(i - 1);
                cur = pts.get(i);
            } else if (n > 1) {
                prev = pts.get(0);
                cur = pts.get(1);
            } else {
                pts.get(0).w = 0f;
                continue;
            }
            double dx = mapToMeters(cur.x) - mapToMeters(prev.x);
            double dy = mapToMeters(cur.y) - mapToMeters(prev.y);
            if (Math.abs(dx) < 1e-9 && Math.abs(dy) < 1e-9) {
                cur.w = i > 0 ? prev.w : 0f;
                continue;
            }
            cur.w = normalizeDeg((float) Math.toDegrees(Math.atan2(dy, dx)));
        }

        quickPicked.clear();
        quickPicked.addAll(pts);
        quickSelected = -1;
        syncPickedToMap();
        refreshQuickSelection();
        StringBuilder msg = new StringBuilder("已导入 ").append(n).append(" 个航点");
        if (fileName != null && !fileName.isEmpty()) msg.append("（").append(fileName).append("）");
        if (clamped > 0) msg.append("，超范围限幅 ").append(clamped).append(" 个");
        if (skipped > 0) msg.append("，跳过无效点 ").append(skipped).append(" 个");
        toast(msg.toString());
    }

    private static Double optFinite(JSONObject o, String key) {
        if (o == null || !o.has(key) || o.isNull(key)) return null;
        Object v = o.opt(key);
        double d;
        if (v instanceof Number) {
            d = ((Number) v).doubleValue();
        } else if (v instanceof String) {
            try {
                d = Double.parseDouble(((String) v).trim());
            } catch (NumberFormatException e) {
                return null;
            }
        } else {
            return null;
        }
        return Double.isFinite(d) ? d : null;
    }

    private static float normalizeDeg(float deg) {
        float d = deg % 360f;
        if (d > 180f) d -= 360f;
        if (d < -180f) d += 360f;
        return d;
    }

    private TaskItem createQuickTask(List<TaskItem.Point> points, float defHeight) {
        TaskItem t = new TaskItem();
        t.id = "QT-" + new SimpleDateFormat("MMddHHmmssSSS", Locale.US).format(new Date());
        t.name = "现场任务 " + new SimpleDateFormat("MM-dd HH:mm", Locale.US).format(new Date());
        t.type = "点云采集";
        t.area = "现场标注";
        t.map = "点云地图";
        t.device = "巡检无人机 U-01";
        t.status = "待执行";
        t.scheme = "高度 " + fmtM(defHeight) + "m · 速度 4m/s";
        t.lastRun = "—";
        t.nextRun = "—";
        t.creator = "遥控器";
        t.createdAt = new SimpleDateFormat("yyyy-MM-dd HH:mm", Locale.US).format(new Date());
        for (TaskItem.Point p : points) {
            t.points.add(p.copy());
        }
        store.tasks.add(0, t);
        taskFilter = null;
        refreshFilters();
        refreshTasks();
        selectTask(t);
        return t;
    }

    /** 任务 JSON 持久化到机载 RK3588（/robot_app/command -> TASKS:SAVE）；okMsg 为空时静默保存 */
    private void saveTaskToDevice(TaskItem t, String okMsg) {
        ros2.callRobotCommand("TASKS:SAVE:" + t.toJson().toString(), (ok, msg) ->
                runOnUiThread(() -> {
                    if (okMsg != null) {
                        toast(ok ? okMsg : "任务已保存（本机暂存），同步机载失败");
                    } else if (!ok) {
                        toast("任务同步机载失败，已本机暂存");
                    }
                }));
    }

    /** 打开任务管理时请求 robot_app_service 获取任务列表（TASKS:LOAD -> 机载 tasks.json） */
    private void loadTasksFromDevice() {
        loadTasksFromDevice(false);
    }

    /**
     * 从机载加载任务列表。
     * keepState=true：静默刷新（保留当前筛选与选中任务），用于平台任务事件/断线重连。
     */
    private void loadTasksFromDevice(boolean keepState) {
        if (taskEmpty == null) return;
        if (tasksLoading) {
            tasksReloadPending = true;
            return;
        }
        tasksLoading = true;
        final String preferId = (keepState && selectedTask != null) ? selectedTask.id : null;
        if (!keepState) {
            // 请求期间先显示读取中，响应后按结果刷新
            taskEmpty.setText("正在从机载读取任务列表…");
            taskEmpty.setVisibility(View.VISIBLE);
        }
        ros2.callRobotCommand("TASKS:LOAD", (ok, msg) -> runOnUiThread(() -> {
            if (destroyFlag) {
                tasksLoading = false;
                return;
            }
            tasksLoading = false;
            // 恢复空态默认文案（列表非空时 refreshTasks/selectTask 会隐藏该视图）
            taskEmpty.setText("请选择左侧任务");
            if (!ok || msg == null || msg.trim().isEmpty()) {
                String why = ok ? "机载任务列表为空" : "机载任务列表读取失败："
                        + (msg == null || msg.isEmpty() ? "无响应" : msg);
                if (!keepState) toast(why);
                refreshTasks();
                if (tasksReloadPending) {
                    tasksReloadPending = false;
                    loadTasksFromDevice(true);
                    return;
                }
                clearPendingTaskEvent();
                return;
            }
            try {
                String s = msg.trim();
                if (!s.startsWith("[")) return;
                JSONArray arr = new JSONArray(s);
                List<TaskItem> list = new ArrayList<>();
                for (int i = 0; i < arr.length(); i++) {
                    list.add(TaskItem.fromJson(arr.getJSONObject(i)));
                }
                // 静默刷新时保留本地运行态：机载 tasks.json 不持久化执行状态，不能用它覆盖
                // 正在执行/已暂停/已完成/异常的本地状态及航点完成进度
                if (keepState) {
                    Map<String, TaskItem> oldById = new HashMap<>();
                    for (TaskItem ot : store.tasks) oldById.put(ot.id, ot);
                    for (TaskItem nt : list) {
                        TaskItem ot = oldById.get(nt.id);
                        if (ot == null) continue;
                        // 平台建图任务状态（待上传/已完成）以机载后端为准，避免保留旧状态导致上传完成后不刷新
                        if (nt.buildMap) continue;
                        if (!"待执行".equals(ot.status)) {
                            nt.status = ot.status;
                            nt.paused = ot.paused;
                            if (ot.points.size() == nt.points.size()) {
                                for (int pi = 0; pi < ot.points.size(); pi++) {
                                    nt.points.get(pi).done = ot.points.get(pi).done;
                                }
                            }
                        }
                    }
                }
                String execIdBefore = (keepState && execTask != null) ? execTask.id : null;
                store.tasks.clear();
                store.tasks.addAll(list);
                if (execIdBefore != null) {
                    execTask = store.findTask(execIdBefore);
                }
                if (!keepState) {
                    taskFilter = null;
                    selectedTask = null;
                }
                refreshFilters();
                refreshTasks();
                TaskItem sel = preferId != null ? store.findTask(preferId) : null;
                if (sel != null && filteredTasks.contains(sel)) {
                    selectTask(sel);
                } else if (!keepState) {
                    selectTask(store.tasks.isEmpty() ? null : store.tasks.get(0));
                }
                if (tasksReloadPending) {
                    tasksReloadPending = false;
                    loadTasksFromDevice(true);
                    return;
                }
                if (pendingTaskEventId != null) {
                    String pid = pendingTaskEventId;
                    String pev = pendingTaskEventName;
                    int ppg = pendingTaskEventProgress;
                    String pmsg = pendingTaskEventMsg;
                    clearPendingTaskEvent();
                    TaskItem pending = store.findTask(pid);
                    if (pending != null) {
                        applyTaskEvent(pending, pev, ppg, pmsg);
                    } else {
                        appendExecLog("任务事件 " + pev + " 对应任务未在机载列表中找到: " + pid);
                    }
                }
            } catch (Exception e) {
                toast("机载任务列表解析失败");
                refreshTasks();
                clearPendingTaskEvent();
            }
        }));
    }

    private void clearPendingTaskEvent() {
        pendingTaskEventId = null;
        pendingTaskEventName = null;
        pendingTaskEventMsg = null;
        pendingTaskEventProgress = 0;
    }
    /** 从机载获取返航预设点，更新已标注航点下拉与点云渲染 */
    private void loadPresetPoints() {
        ros2.callRobotCommand("WAYPT:PRESETS", (ok, msg) -> runOnUiThread(() -> {
            if (!ok || msg == null) return;
            try {
                if (!msg.trim().startsWith("[")) return;
                JSONArray arr = new JSONArray(msg.trim());
                float[][] pts = new float[arr.length()][];
                String[] names = new String[arr.length()];
                int presetCnt = 0;
                for (int i = 0; i < arr.length(); i++) {
                    JSONObject o = arr.getJSONObject(i);
                    pts[i] = new float[]{(float) o.optDouble("x", 0),
                            (float) o.optDouble("y", 0), (float) o.optDouble("z", 0),
                            (float) o.optDouble("yaw", o.optDouble("w", 0))};
                    names[i] = o.optString("name", "P-" + (i + 1));
                    if (o.optBoolean("preset", false)) presetCnt++;
                }
                presetWaypointCount = presetCnt;
                flyMap.clearExtraWaypoints(); // 机载已标注航点为唯一数据源，避免本地临时点重复显示
                flyMap.setPresetPoints(pts, names);
                if (wpIndex >= flyMap.getWaypointCount()) wpIndex = 0;
                tvNavWp.setText(flyMap.waypointLabel(wpIndex) + " ▾");
                syncWaypointsToCloud();
            } catch (Exception ignored) {
            }
        }));
    }

    /** 已标注航点弹窗：与 App 整体风格一致（白底卡片 + 标题栏 + 行内删除），列表可上下滑动 */
    private android.app.Dialog wpDialog;
    private android.app.Dialog confirmDialog;

    private void showWaypointDropdown() {
        int n = flyMap.getWaypointCount();
        if (n == 0) {
            toast("暂无航点");
            return;
        }
        if (wpDialog != null && wpDialog.isShowing()) {
            wpDialog.dismiss();
            return;
        }
        int pad = dp(18);
        // 根布局：深色面板（与指点飞行面板 bg_panel 风格一致）
        LinearLayout content = new LinearLayout(this);
        content.setOrientation(LinearLayout.VERTICAL);
        content.setBackgroundResource(R.drawable.bg_panel);
        content.setPadding(dp(15), dp(15), dp(15), dp(15));

        // 标题栏：标题（白）+ 数量（灰，同面板标签色）
        LinearLayout titleRow = new LinearLayout(this);
        titleRow.setOrientation(LinearLayout.HORIZONTAL);
        titleRow.setGravity(Gravity.CENTER_VERTICAL);
        TextView title = new TextView(this);
        title.setText("已标注航点");
        title.setTextColor(0xFFFFFFFF);
        title.setTextSize(19.5f);
        title.setTypeface(null, android.graphics.Typeface.BOLD);
        title.setLayoutParams(new LinearLayout.LayoutParams(
                0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f));
        titleRow.addView(title);
        TextView count = new TextView(this);
        count.setText("共 " + n + " 个");
        count.setTextColor(0xFF98A2B3);
        count.setTextSize(15f);
        titleRow.addView(count);
        content.addView(titleRow);

        View divider = new View(this);
        divider.setBackgroundColor(0xFF344054);
        LinearLayout.LayoutParams dv = new LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT, dp(1));
        dv.topMargin = dp(12);
        divider.setLayoutParams(dv);
        content.addView(divider);

        // 可滑动航点列表：行内右侧删除按钮（预设点不可删）
        LinearLayout list = new LinearLayout(this);
        list.setOrientation(LinearLayout.VERTICAL);
        for (int i = 0; i < n; i++) {
            final int idx = i;
            LinearLayout row = new LinearLayout(this);
            row.setOrientation(LinearLayout.HORIZONTAL);
            row.setGravity(Gravity.CENTER_VERTICAL);
            int rpad = dp(12);
            row.setPadding(rpad, dp(12), rpad, dp(12));
            TextView name = new TextView(this);
            name.setText(flyMap.waypointLabel(idx));
            name.setTextColor(idx < presetWaypointCount ? 0xFF98A2B3 : 0xFFFFFFFF);
            name.setTextSize(17f);
            name.setLayoutParams(new LinearLayout.LayoutParams(
                    0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f));
            row.addView(name);
            if (idx >= presetWaypointCount) {
                TextView del = new TextView(this);
                del.setText("删除");
                del.setTextColor(0xFFF97066);
                del.setTextSize(16f);
                int dpad = dp(12);
                del.setPadding(dpad, dp(6), dpad, dp(6));
                del.setBackgroundResource(R.drawable.bg_btn_dark);
                del.setOnClickListener(v2 -> confirmDeleteWaypoint(idx));
                row.addView(del);
            }
            row.setOnClickListener(v2 -> {
                wpIndex = idx;
                tvNavWp.setText(flyMap.waypointLabel(wpIndex) + " ▾");
                float wz = flyMap.waypointZ(wpIndex);
                if (wz > 0f) {
                    navHeight = Math.max(RobotConfig.NAV_HEIGHT_MIN,
                            Math.min(RobotConfig.NAV_HEIGHT_MAX, wz));
                    etNavHeight.setText(String.format(Locale.US, "%.1f", navHeight));
                }
                navYaw = normalizeYaw(flyMap.waypointYaw(wpIndex));
                if (etNavYaw != null) etNavYaw.setText(String.format(Locale.US, "%.0f", navYaw));
                updateTempPointRender();
                if (wpDialog != null) wpDialog.dismiss();
            });
            list.addView(row);
            View line = new View(this);
            line.setBackgroundColor(0xFF344054);
            line.setLayoutParams(new LinearLayout.LayoutParams(
                    ViewGroup.LayoutParams.MATCH_PARENT, dp(1)));
            list.addView(line);
        }
        android.widget.ScrollView scroll = new android.widget.ScrollView(this);
        scroll.addView(list);
        LinearLayout.LayoutParams sv = new LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT, dp(330));
        sv.topMargin = dp(6);
        scroll.setLayoutParams(sv);
        content.addView(scroll);

        // 底部按钮：关闭（bg_btn_dark，同指点飞行面板次按钮风格）
        TextView btnClose = new TextView(this);
        btnClose.setText("关 闭");
        btnClose.setGravity(Gravity.CENTER);
        btnClose.setTextColor(0xFFE4E7EC);
        btnClose.setTextSize(17f);
        btnClose.setBackgroundResource(R.drawable.bg_btn_dark);
        LinearLayout.LayoutParams bp = new LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT, dp(48));
        bp.topMargin = dp(14);
        btnClose.setLayoutParams(bp);
        btnClose.setOnClickListener(v -> {
            if (wpDialog != null) wpDialog.dismiss();
        });
        content.addView(btnClose);

        wpDialog = showScaledDialog(new AlertDialog.Builder(this).setView(content), 480);
        wpDialog.setOnDismissListener(d -> wpDialog = null);
    }

    /** 删除航点确认：机载标注航点走 WAYPT:DEL，本地临时点仅本地移除 */
    private void confirmDeleteWaypoint(int idx) {
        if (idx < presetWaypointCount) {
            toast("预设返航点不可删除");
            return;
        }
        final String label = flyMap.waypointLabel(idx);
        int extras = flyMap.getExtraWaypointCount();
        int savedEnd = flyMap.getWaypointCount() - extras;
        boolean isSaved = idx < savedEnd;
        final int delNo = idx - presetWaypointCount + 1;
        // 删除确认弹窗：深色面板风格（与已标注航点弹窗/指点飞行面板一致）
        LinearLayout c = new LinearLayout(this);
        c.setOrientation(LinearLayout.VERTICAL);
        c.setBackgroundResource(R.drawable.bg_panel);
        c.setPadding(dp(18), dp(18), dp(18), dp(18));
        TextView t = new TextView(this);
        t.setText("删除航点");
        t.setTextColor(0xFFFFFFFF);
        t.setTextSize(19.5f);
        t.setTypeface(null, android.graphics.Typeface.BOLD);
        c.addView(t);
        TextView m = new TextView(this);
        m.setText("确定删除「" + label + "」？");
        m.setTextColor(0xFFD0D5DD);
        m.setTextSize(17f);
        LinearLayout.LayoutParams mp = new LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT);
        mp.topMargin = dp(12);
        m.setLayoutParams(mp);
        c.addView(m);
        LinearLayout btnRow = new LinearLayout(this);
        btnRow.setOrientation(LinearLayout.HORIZONTAL);
        LinearLayout.LayoutParams brp = new LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT);
        brp.topMargin = dp(16);
        btnRow.setLayoutParams(brp);
        TextView btnCancel = new TextView(this);
        btnCancel.setText("取 消");
        btnCancel.setGravity(Gravity.CENTER);
        btnCancel.setTextColor(0xFFE4E7EC);
        btnCancel.setTextSize(17f);
        btnCancel.setBackgroundResource(R.drawable.bg_btn_dark);
        btnCancel.setOnClickListener(v -> {
            if (confirmDialog != null) confirmDialog.dismiss();
        });
        TextView btnDel = new TextView(this);
        btnDel.setText("删 除");
        btnDel.setGravity(Gravity.CENTER);
        btnDel.setTextColor(0xFFF97066);
        btnDel.setTextSize(17f);
        btnDel.setBackgroundResource(R.drawable.bg_btn_dark);
        LinearLayout.LayoutParams dlp = new LinearLayout.LayoutParams(
                0, dp(48), 1f);
        dlp.setMarginStart(dp(12));
        btnDel.setLayoutParams(dlp);
        btnCancel.setLayoutParams(new LinearLayout.LayoutParams(0, dp(48), 1f));
        btnRow.addView(btnCancel);
        btnRow.addView(btnDel);
        c.addView(btnRow);
        confirmDialog = showScaledDialog(new AlertDialog.Builder(this).setView(c), 450);
        confirmDialog.setOnDismissListener(d -> confirmDialog = null);
        btnDel.setOnClickListener(v -> {
            if (confirmDialog != null) confirmDialog.dismiss();
            if (isSaved) {
                final boolean finalIsSaved = true;
                ros2.callRobotCommand("WAYPT:DEL:" + delNo, (ok, msg) ->
                        runOnUiThread(() -> {
                            toast(ok ? "已删除：" + label
                                    : "删除失败：" + msg);
                            if (ok) {
                                loadPresetPoints();
                                syncWaypointsToCloud();
                                if (wpIndex >= flyMap.getWaypointCount()) {
                                    wpIndex = 0;
                                    tvNavWp.setText(flyMap.waypointLabel(wpIndex) + " ▾");
                                }
                            }
                        }));
            } else {
                flyMap.removeWaypointAt(idx);
                syncWaypointsToCloud();
                if (wpIndex >= flyMap.getWaypointCount()) wpIndex = 0;
                tvNavWp.setText(flyMap.waypointLabel(wpIndex) + " ▾");
                toast("已移除：" + label + "（机载保存的航点请刷新后删除）");
            }
        });
    }

    private int dp(int v) {
        return Math.round(TypedValue.applyDimension(TypedValue.COMPLEX_UNIT_DIP,
                v, getResources().getDisplayMetrics()));
    }
    /* ---------------- 执行详情 ---------------- */

    private void showExec(TaskItem task) {
        if (task == null) {
            toast("请先选择任务");
            return;
        }
        execTask = task;
        execPaused = task.paused;
        // 作业地图页签：加载任务航点（含 Z 高度）并加载任务关联的点云地图归档
        int nWp = task.points.size();
        if (nWp > 0) {
            float[] wpXs = new float[nWp];
            float[] wpYs = new float[nWp];
            float[] wpZs = new float[nWp];
            String[] wpLabels = new String[nWp];
            float[] wpHeads = new float[nWp];
            for (int i = 0; i < nWp; i++) {
                TaskItem.Point p = task.points.get(i);
                wpXs[i] = p.x;
                wpYs[i] = p.y;
                wpZs[i] = p.height;
                wpLabels[i] = p.name;
                wpHeads[i] = p.w;
            }
            execMap.setWaypoints(wpXs, wpYs, wpLabels, wpHeads, wpZs);
        } else {
            execMap.setWaypoints(null, null, null);
        }
        // 按任务关联地图加载点云；无关联地图时回退当前默认地图点云
        String mapMd5 = task.mapId;
        if (mapMd5 != null && mapMd5.matches("[0-9a-fA-F]{32}")) {
            execMapTaskMapActive = true;
            execMap.setCloud(null, 0);
            ros2.callRobotCommand("MAP:FILE:GET:" + mapMd5, (ok, msg) -> runOnUiThread(() -> {
                if (!ok) {
                    execMapTaskMapActive = false;
                    if (execTask == task) {
                        execMap.setCloud(lastPcdCloud, lastPcdCount);
                        toast("任务地图加载失败：" + msg);
                    }
                }
            }));
        } else {
            execMapTaskMapActive = false;
            execMap.setCloud(lastPcdCloud, lastPcdCount);
        }
        if (cloudMap != null && cloudMap.hasCloud()) {
            applyMapClip(execMap, cloudMap.isZClipActive(), cloudMap.getClipLo(), cloudMap.getClipHi());
        }
        if (execMap != null) execMap.setFlightTrail(null, null);
        execOverlay.setVisibility(View.VISIBLE);
        execTitle.setText(task.name + " · " + task.id);
        boolean execRunningNow = "执行中".equals(task.status);
        boolean showStarting = execRunningNow && !task.paused && execStarting;
        execHint.setText(execPaused ? "已暂停"
                : (showStarting && !execStartingMsg.isEmpty() ? execStartingMsg : task.status));
        execProgress.setText(task.progressPercent() + "%");
        if (execStartProgress != null) {
            execStartProgress.setVisibility(showStarting ? View.VISIBLE : View.GONE);
        }
        btnExecPause.setText(execPaused ? "继续" : "暂停");
        btnExecPause.setVisibility(execRunningNow && !task.buildMap ? View.VISIBLE : View.GONE);
        btnExecStop.setVisibility(execRunningNow ? View.VISIBLE : View.GONE);
        // 实时点云页签：去除预设假数据，由页签定时器实时拉取机载当前点云
        execCloud.setCloud(null, 0);
        execCloudInfo.setText("机载当前实时点云：拉取中…");
        refreshAllZPanels();
        execLog.clear();
        execLog.add(new SimpleDateFormat("HH:mm:ss", Locale.US).format(new Date())
                + "  任务 " + task.id + " 执行详情已打开");
        for (TaskItem.Point p : task.points) {
            execLog.add((p.done ? "✓ " : "○ ") + p.name + (p.done ? " 采集完成" : " 等待执行"));
        }
        renderExecLog();
        showExecTab(TAB_MAP);
        if (latestTelemetry != null) {
            execMap.setDevicePositionMeters(latestTelemetry.posX, latestTelemetry.posY,
                    latestTelemetry.altitude, latestTelemetry.heading, "Uav");
        }
    }

    private void hideExec() {
        execMapTaskMapActive = false;
        execOverlay.setVisibility(View.GONE);
        if (execRtsp != null) execRtsp.stop();
        syncExecLive();
        syncExecGridTimer(false);
    }

    private void showExecTab(int tab) {
        // 详情页仅保留作业地图/执行日志；实时画面与实时点云入口已移除
        if (execRtsp != null) {
            execRtspPlaying = false;
            execRtsp.stop();
        }
        syncExecGridTimer(false);
        execMap.setVisibility(tab == TAB_MAP ? View.VISIBLE : View.GONE);
        if (zclipExecMap != null) zclipExecMap.setVisibility(tab == TAB_MAP ? View.VISIBLE : View.GONE);
        execLiveContainer.setVisibility(View.GONE);
        execCloudContainer.setVisibility(View.GONE);
        execLogContainer.setVisibility(tab == TAB_LOG ? View.VISIBLE : View.GONE);
        setTabChip(btnExecTabMap, tab == TAB_MAP);
        setTabChip(btnExecTabLog, tab == TAB_LOG);
    }

    private void setTabChip(TextView v, boolean selected) {
        v.setBackgroundResource(selected ? R.drawable.bg_btn_primary : R.drawable.bg_btn_white);
        v.setTextColor(selected ? Color.WHITE : 0xFF475467);
    }

    /** 实时画面图层切换：播放中显示视频，否则显示占位提示 */
    private void syncExecLive() {
        boolean live = execTask != null && execLiveContainer.getVisibility() == View.VISIBLE;
        // 同样保留播放器视图，不因缓冲/追帧切到占位底图
        execPlayerView.setVisibility(live ? View.VISIBLE : View.GONE);
        if (execVideoPlaceholder != null) {
            execVideoPlaceholder.setVisibility(View.GONE);
        }
    }

    /** 已采点云页签定时刷新开关：进入页签立即拉取一次，之后每 5s 一次 */
    private void syncExecGridTimer(boolean on) {
        if (on == execGridTimerOn) return;
        execGridTimerOn = on;
        ui.removeCallbacks(execGridTick);
        if (on) {
            redrawRealtimeClouds();
            ui.postDelayed(execGridTick, EXEC_GRID_REFRESH_MS);
        }
    }

    private void toggleExecPause() {
        if (execTask == null) return;
        if (execTask.buildMap) {
            toast("建图任务不支持暂停/恢复");
            return;
        }
        if (!"执行中".equals(execTask.status)) {
            toast("任务未在执行中");
            return;
        }
        execPaused = !execPaused;
        execTask.paused = execPaused;
        btnExecPause.setText(execPaused ? "继续" : "暂停");
        execHint.setText(execPaused ? "已暂停" : "执行中");
        ros2.callRobotCommand(execPaused ? "MISSION:pause" : "MISSION:resume", null);
        appendExecLog((execPaused ? "任务已暂停" : "任务已恢复") + " · " + execTask.id);
        refreshTasks();
    }

    private void stopExecTask() {
        if (execTask == null) return;
        if (!"执行中".equals(execTask.status)) {
            toast("任务未在执行中");
            return;
        }
        final TaskItem task = execTask;
        // 平台下发任务与本地任务一致：离线也可由 App 停止
        ros2.callRobotCommand(task.buildMap ? "MAP:STOP" : "TASK:STOP", null);
        task.status = "待执行";
        task.paused = false;
        appendExecLog("任务已停止 · " + task.id);
        hideExec();
        syncWaypointsToCloud();
        leaveAutoAfterTask();
        refreshFilters();
        refreshTasks();
        toast(task.buildMap ? "建图任务已停止" : "任务已停止");
    }

    private void appendExecLog(String line) {
        execLog.add(new SimpleDateFormat("HH:mm:ss", Locale.US).format(new Date()) + "  " + line);
        renderExecLog();
    }

    private void renderExecLog() {
        StringBuilder sb = new StringBuilder();
        for (String s : execLog) sb.append(s).append('\n');
        execLogView.setText(sb.toString());
        if (execTask != null && execProgress != null) {
            execProgress.setText(execTask.progressPercent() + "%");
        }
    }
    /* ---------------- 采集数据 ---------------- */

    /** 拉取机载采集数据：CLOUDS:DAYS（左侧日期树）+ CLOUDS:LIST（右侧点云列表），5s 防抖 */
    private void loadCloudsFromDevice(boolean force) {
        if (destroyFlag || ros2 == null) return;
        long now = android.os.SystemClock.elapsedRealtime();
        if (!force && now - lastCloudsLoadMs < 5000L) return;
        lastCloudsLoadMs = now;
        ros2.callRobotCommand("CLOUDS:DAYS", (ok, msg) -> {
            if (destroyFlag) return;
            if (!ok) {
                toastCloudsError("采集数据目录加载失败：" + msg);
                return;
            }
            try {
                cloudsTree = CloudTree.fromJson(msg);
            } catch (Exception e) {
                cloudsTree = null;
            }
            refreshMedia();
        });
        ros2.callRobotCommand("CLOUDS:LIST", (ok, msg) -> {
            if (destroyFlag) return;
            if (!ok) {
                toastCloudsError("采集数据列表加载失败：" + msg);
                return;
            }
            applyCloudsList(msg);
        });
    }

    /** 解析机载 CLOUDS:LIST 文件数组，替换本地采集数据列表 */
    private void applyCloudsList(String msg) {
        List<PointCloud> list = new ArrayList<>();
        try {
            JSONArray arr = new JSONArray(msg);
            for (int i = 0; i < arr.length(); i++) {
                JSONObject o = arr.getJSONObject(i);
                String id = o.optString("id", "");
                if (id.isEmpty()) continue;
                long sizeBytes = o.optLong("size", 0);
                String mtime = o.optString("mtime", "");
                PointCloud c = new PointCloud(id, "", "", "机载", "点云",
                        o.optString("date", ""),
                        mtime.length() >= 16 ? mtime.substring(11, 16) : "",
                        humanSize(sizeBytes), PointCloud.STATUS_ARCHIVED, 0, null);
                c.customName = o.optString("name", id);
                c.sizeBytes = sizeBytes;
                c.path = o.optString("path", "");
                list.add(c);
            }
        } catch (Exception e) {
            toastCloudsError("采集数据解析失败：" + e.getMessage());
            return;
        }
        store.clouds.clear();
        store.clouds.addAll(list);
        // 机载目录变化后，原筛选日期可能已不存在，回退到"全部"
        if (cloudsTree != null && !cloudsTree.hasDate(mediaDateFilter)) mediaDateFilter = null;
        // 刷新后同步选中态：原选中项在新列表中找回；找不到（或无选中）时默认选中第一项
        if (selectedCloud != null) {
            PointCloud keep = null;
            for (PointCloud c : store.clouds) {
                if (c.id.equals(selectedCloud.id)) { keep = c; break; }
            }
            selectedCloud = keep;
            if (keep != null) {
                selectCloud(keep);
            } else if (!store.clouds.isEmpty()) {
                selectCloud(store.clouds.get(0));
            } else {
                clearMediaPreview();
            }
        } else if (!store.clouds.isEmpty()) {
            // 进入采集数据页首次加载：列表有数据时默认选中第一个点云
            selectCloud(store.clouds.get(0));
        }
        refreshMedia();
    }

    private void toastCloudsError(String msg) {
        long now = android.os.SystemClock.elapsedRealtime();
        if (now - lastCloudsErrToastMs < 3000L) return;
        lastCloudsErrToastMs = now;
        toast(msg);
    }

    private static String humanSize(long bytes) {
        if (bytes <= 0) return "0B";
        if (bytes < 1024) return bytes + "B";
        if (bytes < 1024 * 1024) return String.format(Locale.US, "%.1fKB", bytes / 1024f);
        if (bytes < 1024L * 1024 * 1024) return String.format(Locale.US, "%.1fMB", bytes / 1024f / 1024f);
        return String.format(Locale.US, "%.2fGB", bytes / 1024f / 1024f / 1024f);
    }

    private void refreshMedia() {
        List<PointCloud> filtered = new ArrayList<>();
        for (PointCloud c : store.clouds) {
            if (mediaDateFilter == null || mediaDateFilter.equals(c.date)) filtered.add(c);
        }
        mediaAdapter.submit(filtered);
        // 左侧日期树优先使用机载 CLOUDS:DAYS 权威数据，机载不可达时回退本地构建
        dateTreeAdapter.submit(cloudsTree != null ? cloudsTree : buildCloudTree(store.clouds), mediaDateFilter);
        tvMediaSummary.setText("共 " + (cloudsTree != null && cloudsTree.total > 0
                ? cloudsTree.total : store.clouds.size()) + " 项");

        mediaStats.setText("共 " + filtered.size() + " 项 · 机载本地归档（不上传平台）");
        if (selectedCloud != null) mediaAdapter.setSelectedId(selectedCloud.id);
    }

    /** 由采集数据列表构建「月 / 日」目录树（结构同机载 CLOUDS:DAYS：全部/月/日三级） */
    private static CloudTree buildCloudTree(List<PointCloud> clouds) {
        CloudTree tree = new CloudTree();
        tree.total = clouds.size();
        for (PointCloud c : clouds) {
            if (c.date == null || c.date.length() < 10) continue;
            String mk = c.monthKey();
            CloudTree.Month m = null;
            for (CloudTree.Month x : tree.months) {
                if (x.month.equals(mk)) { m = x; break; }
            }
            if (m == null) {
                m = new CloudTree.Month();
                m.month = mk;
                tree.months.add(m);
            }
            m.count++;
            CloudTree.Day d = null;
            for (CloudTree.Day x : m.days) {
                if (x.date.equals(c.date)) { d = x; break; }
            }
            if (d == null) {
                d = new CloudTree.Day();
                d.date = c.date;
                m.days.add(d);
            }
            d.count++;
        }
        return tree;
    }

    private void selectCloud(PointCloud c) {
        selectedCloud = c;
        mediaAdapter.setSelectedId(c.id);

        boolean expired = c.isExpired();
        mediaExpired.setVisibility(expired ? View.VISIBLE : View.GONE);
        mediaActionRow1.setVisibility(View.VISIBLE);

        mediaInfo.setText("文件：" + c.fileName()
                + "\n大小：" + c.size
                + "\n采集时间：" + c.date + " " + c.time
                + (c.taskName == null || c.taskName.isEmpty() ? ""
                        : "\n任务：" + c.taskName + " · " + c.point)
                + "\n状态：" + c.status + "（仅存机载，不上传平台）"
                + (c.failureReason != null ? "\n失败原因：" + c.failureReason + "（" + c.progress + "%）" : ""));
    }

    private void clearMediaPreview() {
        mediaExpired.setVisibility(View.GONE);
        mediaActionRow1.setVisibility(View.GONE);
        mediaInfo.setText("选中一项后在此预览");
    }

    private void showCloudDetail() {
        if (selectedCloud == null) return;
        PointCloud c = selectedCloud;
        cloudDetailProgress.setText("等待机载下发…");
        cloudDetailProgress.setVisibility(View.VISIBLE);
        cloudDetailBar.setVisibility(View.GONE);
        cloudDetailView.setCloud(null, 0);
        cloudDetailActive = true;
        cloudOverlay.setVisibility(View.VISIBLE);
        // 请求机载下发该文件的 1.5m 体素降采样点云（分块回传 /robot_app/cloud_file）
        ros2.callRobotCommand("CLOUD:FILE:GET:" + c.id, (ok, m) -> {
            if (!ok && cloudDetailProgress != null) {
                cloudDetailProgress.setText("加载失败：" + m);
            }
        });
    }

    private void hideCloudDetail() {
        cloudOverlay.setVisibility(View.GONE);
        cloudDetailActive = false;
    }



    private void confirmDeleteCloud() {
        if (selectedCloud == null) return;
        final PointCloud c = selectedCloud;
        // 删除确认弹窗：白底卡片风格（与采集数据管理页面一致）
        LinearLayout c1 = new LinearLayout(this);
        c1.setOrientation(LinearLayout.VERTICAL);
        c1.setBackgroundResource(R.drawable.bg_card_white);
        c1.setPadding(dp(18), dp(18), dp(18), dp(18));
        TextView t = new TextView(this);
        t.setText("删除采集数据");
        t.setTextColor(0xFF101828);
        t.setTextSize(19.5f);
        t.setTypeface(null, android.graphics.Typeface.BOLD);
        c1.addView(t);
        TextView m = new TextView(this);
        m.setText("确定删除「" + c.fileName() + "」？删除后不可恢复。");
        m.setTextColor(0xFF475467);
        m.setTextSize(17f);
        LinearLayout.LayoutParams mp = new LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT);
        mp.topMargin = dp(12);
        m.setLayoutParams(mp);
        c1.addView(m);
        LinearLayout btnRow = new LinearLayout(this);
        btnRow.setOrientation(LinearLayout.HORIZONTAL);
        LinearLayout.LayoutParams brp = new LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT);
        brp.topMargin = dp(16);
        btnRow.setLayoutParams(brp);
        TextView btnCancel = new TextView(this);
        btnCancel.setText("取 消");
        btnCancel.setGravity(Gravity.CENTER);
        btnCancel.setTextColor(0xFF344054);
        btnCancel.setTextSize(17f);
        btnCancel.setBackgroundResource(R.drawable.bg_btn_white);
        btnCancel.setLayoutParams(new LinearLayout.LayoutParams(0, dp(48), 1f));
        TextView btnDel = new TextView(this);
        btnDel.setText("删 除");
        btnDel.setGravity(Gravity.CENTER);
        btnDel.setTextColor(0xFFD92D20);
        btnDel.setTextSize(17f);
        btnDel.setBackgroundResource(R.drawable.bg_btn_white);
        LinearLayout.LayoutParams dlp = new LinearLayout.LayoutParams(0, dp(48), 1f);
        dlp.setMarginStart(dp(12));
        btnDel.setLayoutParams(dlp);
        btnRow.addView(btnCancel);
        btnRow.addView(btnDel);
        c1.addView(btnRow);
        confirmDialog = showScaledDialog(new AlertDialog.Builder(this).setView(c1), 450);
        confirmDialog.setOnDismissListener(d -> confirmDialog = null);
        btnCancel.setOnClickListener(v -> {
            if (confirmDialog != null) confirmDialog.dismiss();
        });
        btnDel.setOnClickListener(v -> {
            if (confirmDialog != null) confirmDialog.dismiss();
            // 同步删除机载归档文件（CLOUD:DEL），成功后才更新本地列表；失败时保留数据
            ros2.callRobotCommand("CLOUD:DEL:" + c.id, (ok, msg) ->
                    runOnUiThread(() -> {
                        if (!ok) {
                            toast("机载删除失败：" + msg);
                            return;
                        }
                        store.clouds.remove(c);
                        if (selectedCloud == c) {
                            selectedCloud = null;
                            clearMediaPreview();
                        }
                        refreshMedia();
                        // 强制刷新日期树与列表（移除空日期目录）
                        loadCloudsFromDevice(true);
                        toast("已删除：" + c.fileName());
                    }));
        });
    }

    /* ---------------- 地图管理 ---------------- */

    /** 地图管理页初始化：绑定三栏视图（建图发起 / 地图列表 / 地图详情）。 */
    private void setupMapsPage() {
        etMapName = pageMaps.findViewById(R.id.et_map_name);
        tvMapStatus = pageMaps.findViewById(R.id.tv_map_status);
        mapStartProgress = pageMaps.findViewById(R.id.pb_map_start);
        mapList = pageMaps.findViewById(R.id.map_list);
        ImageView ivMapImg = pageMaps.findViewById(R.id.iv_map_img);
        final TextView tvMapImgState = pageMaps.findViewById(R.id.tv_map_img_state);
        tvMapDetail = pageMaps.findViewById(R.id.tv_map_detail);
        ivMapImgRef = ivMapImg;
        tvMapImgStateRef = tvMapImgState;
        mapTvSummary = pageMaps.findViewById(R.id.tv_maps_summary);

        mapList.setLayoutManager(new LinearLayoutManager(this));
        mapAdapter = new MapListAdapter();
        mapAdapter.setOnMapClickListener(this::onMapItemClicked);
        mapList.setAdapter(mapAdapter);

        btnMapBuild = pageMaps.findViewById(R.id.btn_map_build);
        btnMapBuild.setOnClickListener(v -> {
            if (mapBuildActive) stopMapBuild();
            else startMapBuild();
        });
        updateMapBuildButton();
        pageMaps.findViewById(R.id.btn_map_refresh).setOnClickListener(v -> loadMapList());
        View mapOfflineBtn = pageMaps.findViewById(R.id.btn_map_offline);
        if (mapOfflineBtn != null) mapOfflineBtn.setOnClickListener(v -> showOfflineBuildTasksDialog());
        pageMaps.findViewById(R.id.btn_map_default).setOnClickListener(v -> setDefaultMap());
        pageMaps.findViewById(R.id.btn_map_detail).setOnClickListener(v -> showMapDetail());
        pageMaps.findViewById(R.id.btn_map_delete).setOnClickListener(v -> confirmDeleteMap());
        // 地图点云详情覆盖层（与采集数据「查看详情」同一交互）
        mapCloudOverlay = pageMaps.findViewById(R.id.map_cloud_overlay);
        mapCloudProgress = pageMaps.findViewById(R.id.tv_mcd_progress);
        mapCloudBar = pageMaps.findViewById(R.id.pb_mcd);
        mapCloudView = pageMaps.findViewById(R.id.mcd_cloud);
        mapDetailActive = false;
        // 栅格图放大查看：点击图片放大，点击任意处关闭
        mapImgViewer = pageMaps.findViewById(R.id.map_img_viewer);
        mapImgViewerImg = pageMaps.findViewById(R.id.iv_map_viewer);
        if (mapImgViewer != null) {
            mapImgViewer.setOnClickListener(v -> mapImgViewer.setVisibility(View.GONE));
        }
        if (ivMapImg != null) {
            ivMapImg.setOnClickListener(v -> {
                if (mapImgBitmap != null && mapImgViewer != null && mapImgViewerImg != null) {
                    mapImgViewerImg.setImageBitmap(mapImgBitmap);
                    mapImgViewer.setVisibility(View.VISIBLE);
                }
            });
        }
        // 两个实时点云页面统一：地图管理「实时点云」直接跳到控制台实时点云页；
        // 航点相关按钮收进地图选项，点击航点管理只展开/收起浮动面板
        mapLiveOverlay = pageMaps.findViewById(R.id.map_live_overlay);
        mapLiveCloud = pageMaps.findViewById(R.id.mlive_cloud);
        mapLiveInfo = pageMaps.findViewById(R.id.tv_mlive_info);
        if (mapLiveCloud != null) {
            mapLiveCloud.setViewMode(mapViewMode);
            mapLiveCloud.setShowTf(false);
        }
        mapLiveOverlay.setClickable(true);
        pageMaps.findViewById(R.id.btn_map_live).setOnClickListener(v -> showMapLiveCloud());
        if (mapLiveOverlay != null) mapLiveOverlay.setVisibility(View.GONE);
        pageMaps.findViewById(R.id.btn_mlive_refresh).setOnClickListener(
                v -> redrawRealtimeClouds());

        btnMapMark = pageMaps.findViewById(R.id.btn_map_mark);
        mapWpInfo = pageMaps.findViewById(R.id.tv_mapwp_info);
        mapWpPanel = pageMaps.findViewById(R.id.map_wp_panel);
        btnMapWpManage = pageMaps.findViewById(R.id.btn_map_wp_manage);
        // 航点管理在左、记录当前位置在右，各占标题栏一半宽，整体与标题栏左右对齐
        if (rightMapSection instanceof LinearLayout) {
            LinearLayout markRow = new LinearLayout(this);
            markRow.setOrientation(LinearLayout.HORIZONTAL);
            LinearLayout.LayoutParams rlp = new LinearLayout.LayoutParams(
                    ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT);
            rlp.topMargin = dp(10);
            if (btnMapWpManage != null) {
                restyleMapOptionButton(btnMapWpManage, "▸ 航点管理");
                ViewParent qp = btnMapWpManage.getParent();
                if (qp instanceof ViewGroup) ((ViewGroup) qp).removeView(btnMapWpManage);
                LinearLayout col = new LinearLayout(this);
                col.setOrientation(LinearLayout.VERTICAL);
                LinearLayout.LayoutParams clp = new LinearLayout.LayoutParams(
                        0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f);
                clp.rightMargin = dp(2);
                markRow.addView(col, clp);
                LinearLayout.LayoutParams mlp = new LinearLayout.LayoutParams(
                        ViewGroup.LayoutParams.MATCH_PARENT, dp(28));
                col.addView(btnMapWpManage, mlp);
            }
            if (btnMapMark != null) {
                ViewParent mp = btnMapMark.getParent();
                if (mp instanceof ViewGroup) ((ViewGroup) mp).removeView(btnMapMark);
                LinearLayout.LayoutParams blp = new LinearLayout.LayoutParams(
                        0, dp(135), 1f);
                // 记录当前位置是特殊功能按键，保留独立的玻璃大按钮样式，不与其他普通按钮对标
                btnMapMark.setBackgroundResource(R.drawable.bg_btn_glass);
                btnMapMark.setText("记录当前位置");
                btnMapMark.setTextColor(0xFF1D2939);
                btnMapMark.setTextSize(15f);
                btnMapMark.setPadding(dp(8), 0, dp(8), 0);
                btnMapMark.setGravity(Gravity.CENTER);
                markRow.addView(btnMapMark, blp);
                btnMapMark.setVisibility(View.VISIBLE);
            }
            ((LinearLayout) rightMapSection).addView(markRow, rlp);
        }
        if (mapWpPanel != null && pageConsole != null) {
            ViewParent wp = mapWpPanel.getParent();
            if (wp instanceof ViewGroup) ((ViewGroup) wp).removeView(mapWpPanel);
            FrameLayout.LayoutParams wlp = new FrameLayout.LayoutParams(
                    ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT);
            wlp.gravity = Gravity.TOP | Gravity.START;
            wlp.leftMargin = dp(15);
            wlp.topMargin = dp(15);
            ((FrameLayout) pageConsole).addView(mapWpPanel, wlp);
            mapWpPanel.setVisibility(View.GONE);
        }
        // 统一实时点云页上的取点/航点管理：点击 consoleLiveCloud 直接打点
        if (consoleLiveCloud != null) {
            consoleLiveCloud.setPickMode(true);
            consoleLiveCloud.setOnPointPickListener((wx, wy) -> {
                float nx = metersToNorm(wx), ny = metersToNorm(wy);
                if (nx < 0f || nx > 1f || ny < 0f || ny > 1f) {
                    toast("取点超出地图范围");
                    return;
                }
                addMapMarkPoint(nx, ny);
            });
            consoleLiveCloud.setShowTf(false);
            consoleLiveCloud.setViewMode(mapViewMode);
        }
        btnMapMark.setOnClickListener(v -> addCurrentUavWaypoint());
        btnMapWpManage.setOnClickListener(v -> setMapWpPanelExpanded(!mapWpPanelExpanded));
        mapWpPanel.findViewById(R.id.btn_mapwp_undo).setOnClickListener(v -> {
            if (mapMarkPicked.isEmpty()) {
                toast("暂无可撤销的航点");
                return;
            }
            mapMarkPicked.remove(mapMarkPicked.size() - 1);
            mapMarkTaskGenerated = false;
            mapMarkTaskId = null;
            syncMapWpWaypoints();
            refreshMapMarkInfo();
            toast("已撤销上一个航点，剩余 " + mapMarkPicked.size() + " 个");
        });
        mapWpPanel.findViewById(R.id.btn_mapwp_clear).setOnClickListener(v -> {
            mapMarkPicked.clear();
            mapMarkTaskGenerated = false;
            mapMarkTaskId = null;
            syncMapWpWaypoints();
            refreshMapMarkInfo();
            toast("已清空建图标记航点");
        });
        mapWpPanel.findViewById(R.id.btn_mapwp_export).setOnClickListener(
                v -> exportWaypointsJson(mapMarkPicked, "waypoints"));
        mapWpPanel.findViewById(R.id.btn_mapwp_gen).setOnClickListener(
                v -> generateTaskFromMapMarks(true));
    }

    /** 地图选项里的小按钮统一深色样式 */
    private void restyleMapOptionButton(TextView tv, String text) {
        tv.setText(text);
        tv.setBackgroundResource(R.drawable.bg_btn_dark);
        tv.setTextColor(0xFFFFFFFF);
        tv.setTextSize(12f);
        tv.setPadding(dp(6), 0, dp(6), 0);
        tv.setGravity(Gravity.CENTER);
    }

    /** 展开/收起实时点云页的航点管理按钮面板（不跳页面） */
    private void setMapWpPanelExpanded(boolean expanded) {
        mapWpPanelExpanded = expanded;
        if (mapWpPanel != null) mapWpPanel.setVisibility(expanded ? View.VISIBLE : View.GONE);
        if (btnMapWpManage != null) btnMapWpManage.setText(expanded ? "▾ 收起" : "▸ 航点管理");
        syncMapWpWaypoints();
    }

    /** 一键把无人机当前 ENU 位置加入建图标记航点 */
    private void addCurrentUavWaypoint() {
        Telemetry t = latestTelemetry;
        if (t == null || t.timestampMs <= 0) {
            toast("暂未获取到无人机当前位置");
            return;
        }
        float x, y;
        if (!Float.isNaN(t.posX) && !Float.isNaN(t.posY)) {
            // 优先使用与点云同帧的 /pcl_pose
            x = t.posX;
            y = t.posY;
        } else {
            // 无 /pcl_pose 时回退遥测中的 PX4 本地 ENU 位置
            x = (t.mapX - 0.5f) * 2f * RobotConfig.MAP_RANGE_M;
            y = (t.mapY - 0.5f) * 2f * RobotConfig.MAP_RANGE_M;
        }
        float nx = metersToNorm(x);
        float ny = metersToNorm(y);
        if (nx < 0f || nx > 1f || ny < 0f || ny > 1f) {
            toast("无人机当前位置超出地图范围");
            return;
        }
        addMapMarkPointAt(nx, ny, normalizeDeg(t.heading));
    }

    /** 点击点云地图添加建图航点（默认高度 3m，航向按上一航点→本航点自动推算） */
    private void addMapMarkPoint(float nx, float ny) {
        float px = clampNorm(nx), py = clampNorm(ny);
        float w = 0f;
        if (!mapMarkPicked.isEmpty()) {
            TaskItem.Point prev = mapMarkPicked.get(mapMarkPicked.size() - 1);
            double dx = mapToMeters(px) - mapToMeters(prev.x);
            double dy = mapToMeters(py) - mapToMeters(prev.y);
            if (Math.abs(dx) > 1e-6 || Math.abs(dy) > 1e-6) {
                w = normalizeDeg((float) Math.toDegrees(Math.atan2(dy, dx)));
            } else {
                w = prev.w;
            }
        }
        addMapMarkPointAt(px, py, w);
    }

    /** 以指定位置和航向添加航点（当前位置记录使用无人机实时 heading） */
    private void addMapMarkPointAt(float nx, float ny, float yawDeg) {
        float px = clampNorm(nx), py = clampNorm(ny);
        float w = normalizeDeg(yawDeg);
        mapMarkPicked.add(new TaskItem.Point(
                String.format(Locale.US, "P-%02d", mapMarkPicked.size() + 1),
                false, px, py, RobotConfig.DEFAULT_TASK_HEIGHT_M, w));
        syncMapWpWaypoints();
        refreshMapMarkInfo();
        toast("已添加航点 " + mapMarkPicked.size() + "（yaw " + Math.round(w) + "°）");
    }

    /** 同步建图标记航点到实时点云视图（世界 ENU 米坐标，与点云同一投影）；无标记时恢复地图页航线 */
    private void syncMapWpWaypoints() {
        if (btnMapMark != null) {
            btnMapMark.setText("记录当前位置");
        }
        if (mapMarkPicked.isEmpty()) {
            applyMapRouteToLiveClouds();
            return;
        }
        int n = mapMarkPicked.size();
        float[] xs = new float[n];
        float[] ys = new float[n];
        float[] zs = new float[n];
        float[] yaws = new float[n];
        String[] labels = new String[n];
        for (int i = 0; i < n; i++) {
            TaskItem.Point p = mapMarkPicked.get(i);
            xs[i] = mapToMeters(p.x);
            ys[i] = mapToMeters(p.y);
            zs[i] = p.height;
            yaws[i] = p.w;
            labels[i] = p.name;
        }
        if (mapLiveCloud != null) mapLiveCloud.setWaypoints(xs, ys, labels, zs, yaws);
        if (consoleLiveCloud != null) consoleLiveCloud.setWaypoints(xs, ys, labels, zs, yaws);
        if (miniLiveCloud != null) miniLiveCloud.setWaypoints(xs, ys, labels, zs, yaws);
        if (execCloud != null) execCloud.setWaypoints(xs, ys, labels, zs, yaws);
    }

    private void refreshMapMarkInfo() {
        if (mapWpInfo != null) {
            mapWpInfo.setText("已标记 " + mapMarkPicked.size() + " 个航点");
        }
    }

    /** 建图标记生成任务（auto=true 由建图完成自动触发） */
    private void generateTaskFromMapMarks(boolean manual) {
        if (mapMarkPicked.isEmpty()) {
            if (manual) toast("请先在地图点云上点击标记航点");
            return;
        }
        if (mapMarkTaskGenerated) {
            if (manual) toast("本次标记已生成任务，可在任务管理查看或导出 JSON");
            return;
        }
        mapMarkTaskGenerated = true;
        TaskItem t = createMapMarkTask(mapMarkPicked);
        mapMarkTaskId = t.id;
        saveQuickTaskToService(t);
        toast((manual ? "已生成任务：" : "建图完成，已生成任务：") + t.name
                + "（" + t.points.size() + " 个航点，可在「航点管理」导出 JSON）");
    }

    /** 由建图标记航点创建任务（与现场建任务同一数据模型，可执行/编辑/导出） */
    private TaskItem createMapMarkTask(List<TaskItem.Point> points) {
        TaskItem t = new TaskItem();
        Date now = new Date();
        t.id = "QT-" + new SimpleDateFormat("MMddHHmmssSSS", Locale.US).format(now);
        String mapName = mapBuildName == null ? "" : mapBuildName.trim();
        t.name = (mapName.isEmpty() ? "建图航点任务" : "建图航点任务-" + mapName)
                + " " + new SimpleDateFormat("MM-dd HH:mm", Locale.US).format(now);
        t.type = "点云采集";
        t.area = "建图标记";
        t.map = "点云地图";
        t.device = "巡检无人机 U-01";
        t.status = "待执行";
        t.scheme = "高度 " + fmtM(RobotConfig.DEFAULT_TASK_HEIGHT_M) + "m · 速度 4m/s";
        t.lastRun = "—";
        t.nextRun = "—";
        t.creator = "遥控器";
        t.createdAt = new SimpleDateFormat("yyyy-MM-dd HH:mm", Locale.US).format(now);
        for (TaskItem.Point p : points) {
            t.points.add(p.copy());
        }
        store.tasks.add(0, t);
        taskFilter = null;
        refreshFilters();
        refreshTasks();
        selectTask(t);
        return t;
    }

    /** 导出航点 JSON（与 Web pcd.html 导出格式一致，可被 Web 与 App 重新导入） */
    private void exportWaypointsJson(List<TaskItem.Point> points, String filePrefix) {
        if (points == null || points.isEmpty()) {
            toast("暂无航点可导出");
            return;
        }
        try {
            JSONObject root = new JSONObject();
            root.put("schema", "uav.route");
            root.put("version", 1);
            root.put("frame", "map");
            root.put("count", points.size());
            root.put("defaultSpeed", 2.0);
            JSONArray arr = new JSONArray();
            for (int i = 0; i < points.size(); i++) {
                TaskItem.Point p = points.get(i);
                JSONObject o = new JSONObject();
                o.put("index", i + 1);
                o.put("x", roundTo(mapToMeters(p.x), 3));
                o.put("y", roundTo(mapToMeters(p.y), 3));
                o.put("z", roundTo(p.height, 2));
                o.put("d", roundTo((float) Math.toRadians(p.w), 4));
                o.put("speed", roundTo(p.speed > 0f ? p.speed : 2.0f, 3));
                o.put("key", p.key);
                if (p.endActions != null && p.endActions.length() > 0) {
                    o.put("endActions", new JSONArray(p.endActions.toString()));
                }
                arr.put(o);
            }
            root.put("waypoints", arr);
            pendingExportJson = root.toString(2);
        } catch (Exception e) {
            toast("生成航点 JSON 失败：" + e.getMessage());
            return;
        }
        String name = filePrefix + "_"
                + new SimpleDateFormat("yyyyMMdd_HHmm", Locale.US).format(new Date()) + ".json";
        exportWaypointsLauncher.launch(name);
    }

    /** TaskItem 存归一化坐标与度数，导出为 Web 格式的 ENU 米与弧度，需按米制/弧度换算 */
    private static float roundTo(float v, int digits) {
        double factor = Math.pow(10, digits);
        return (float) (Math.round(v * factor) / factor);
    }

    private void onExportWaypointsUri(Uri uri) {
        final String data = pendingExportJson;
        if (uri == null || data == null) return;
        new Thread(() -> {
            String error = null;
            try (OutputStream os = getContentResolver().openOutputStream(uri, "wt")) {
                if (os == null) throw new IOException("无法打开输出文件");
                os.write(data.getBytes(StandardCharsets.UTF_8));
                os.flush();
            } catch (Exception e) {
                error = e.getMessage() != null ? e.getMessage() : e.toString();
            }
            final String err = error;
            runOnUiThread(() -> toast(err == null ? "航点 JSON 已导出" : "导出失败：" + err));
        }, "waypoint-export").start();
    }

    /** 打开实时点云：统一跳到控制台「实时点云」页并展开地图选项 */
    private void showMapLiveCloud() {
        if (mapImgViewer != null && mapImgViewer.getVisibility() == View.VISIBLE) {
            mapImgViewer.setVisibility(View.GONE);
        }
        showPage(PAGE_CONSOLE);
        switchView(VIEW_LIVE);
        selectRightTab(2);
        setMapWpPanelExpanded(false);
        syncMapWpWaypoints();
    }

    private void hideMapLiveCloud() {
        if (mapLiveOverlay != null) mapLiveOverlay.setVisibility(View.GONE);
        setMapWpPanelExpanded(false);
        syncMapLiveTimer(false);
    }

    private void syncMapLiveTimer(boolean on) {
        if (on == mapLiveTimerOn) return;
        mapLiveTimerOn = on;
        ui.removeCallbacks(mapLiveTick);
        if (on) {
            redrawRealtimeClouds();
            ui.postDelayed(mapLiveTick, EXEC_GRID_REFRESH_MS);
        }
    }

    /** 「设为默认」：把选中地图的 pcd 覆盖机载默认点云文件（MAP:SET:DEFAULT，白底卡片确认弹窗）。 */
    private void setDefaultMap() {
        if (selectedMap == null) {
            toast("请先在列表中选择地图");
            return;
        }
        final MapItem m = selectedMap;
        LinearLayout c = new LinearLayout(this);
        c.setOrientation(LinearLayout.VERTICAL);
        c.setBackgroundResource(R.drawable.bg_card_white);
        c.setPadding(dp(18), dp(18), dp(18), dp(18));
        TextView t = new TextView(this);
        t.setText("设为默认地图");
        t.setTextColor(0xFF101828);
        t.setTextSize(19.5f);
        t.setTypeface(null, android.graphics.Typeface.BOLD);
        c.addView(t);
        TextView msg = new TextView(this);
        msg.setText("确定把「" + m.name + "」设为默认地图？将覆盖机载默认点云文件。");
        msg.setTextColor(0xFF475467);
        msg.setTextSize(17f);
        LinearLayout.LayoutParams mp = new LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT);
        mp.topMargin = dp(12);
        msg.setLayoutParams(mp);
        c.addView(msg);
        LinearLayout btnRow = new LinearLayout(this);
        btnRow.setOrientation(LinearLayout.HORIZONTAL);
        LinearLayout.LayoutParams brp = new LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT);
        brp.topMargin = dp(16);
        btnRow.setLayoutParams(brp);
        TextView btnCancel = new TextView(this);
        btnCancel.setText("取 消");
        btnCancel.setGravity(Gravity.CENTER);
        btnCancel.setTextColor(0xFF344054);
        btnCancel.setTextSize(17f);
        btnCancel.setBackgroundResource(R.drawable.bg_btn_white);
        btnCancel.setLayoutParams(new LinearLayout.LayoutParams(0, dp(48), 1f));
        TextView btnOk = new TextView(this);
        btnOk.setText("确 定");
        btnOk.setGravity(Gravity.CENTER);
        btnOk.setTextColor(0xFFFFFFFF);
        btnOk.setTextSize(17f);
        btnOk.setBackgroundResource(R.drawable.bg_btn_primary);
        LinearLayout.LayoutParams olp = new LinearLayout.LayoutParams(0, dp(48), 1f);
        olp.setMarginStart(dp(12));
        btnOk.setLayoutParams(olp);
        btnRow.addView(btnCancel);
        btnRow.addView(btnOk);
        c.addView(btnRow);
        confirmDialog = showScaledDialog(new AlertDialog.Builder(this).setView(c), 450);
        confirmDialog.setOnDismissListener(d -> confirmDialog = null);
        btnCancel.setOnClickListener(v -> {
            if (confirmDialog != null) confirmDialog.dismiss();
        });
        btnOk.setOnClickListener(v -> {
            if (confirmDialog != null) confirmDialog.dismiss();
            ros2.callRobotCommand("MAP:SET:DEFAULT:" + m.md5, (ok, msg2) ->
                    runOnUiThread(() -> {
                        toast(ok
                                ? "已设为默认地图：" + m.name
                                : "设置失败：" + msg2);
                        if (ok) {
                            // 机载默认点云文件已更新：刷新点云地图与已标注航点
                            // （航点按点云MD5存储，地图已切换；loadPresetPoints 内同步下拉框与点云渲染）
                            ros2.callRobotCommand("UAV:PCD_REFRESH", (ok2, msg3) -> {
                                if (!ok2) toast("点云地图刷新失败：" + msg3);
                            });
                            loadPresetPoints();
                        }
                    }));
        });
    }

    /** 「删除」：删除选中地图（MAP:DEL，白底卡片确认弹窗与地图管理页风格一致）。 */
    private void confirmDeleteMap() {
        if (selectedMap == null) {
            toast("请先在列表中选择地图");
            return;
        }
        final MapItem m = selectedMap;
        LinearLayout c = new LinearLayout(this);
        c.setOrientation(LinearLayout.VERTICAL);
        c.setBackgroundResource(R.drawable.bg_card_white);
        c.setPadding(dp(18), dp(18), dp(18), dp(18));
        TextView t = new TextView(this);
        t.setText("删除地图");
        t.setTextColor(0xFF101828);
        t.setTextSize(19.5f);
        t.setTypeface(null, android.graphics.Typeface.BOLD);
        c.addView(t);
        TextView msg = new TextView(this);
        msg.setText("确定删除地图「" + m.name + "」？其点云、栅格图及地图文件夹将一并删除。"
                + (m.md5.equals(homeMapMd5) ? "\n\n该地图是当前首页地图，删除后将自动切换到其它地图。" : ""));
        msg.setTextColor(0xFF475467);
        msg.setTextSize(17f);
        LinearLayout.LayoutParams mp = new LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT);
        mp.topMargin = dp(12);
        msg.setLayoutParams(mp);
        c.addView(msg);
        LinearLayout btnRow = new LinearLayout(this);
        btnRow.setOrientation(LinearLayout.HORIZONTAL);
        LinearLayout.LayoutParams brp = new LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT);
        brp.topMargin = dp(16);
        btnRow.setLayoutParams(brp);
        TextView btnCancel = new TextView(this);
        btnCancel.setText("取 消");
        btnCancel.setGravity(Gravity.CENTER);
        btnCancel.setTextColor(0xFF344054);
        btnCancel.setTextSize(17f);
        btnCancel.setBackgroundResource(R.drawable.bg_btn_white);
        btnCancel.setLayoutParams(new LinearLayout.LayoutParams(0, dp(48), 1f));
        TextView btnDel = new TextView(this);
        btnDel.setText("删 除");
        btnDel.setGravity(Gravity.CENTER);
        btnDel.setTextColor(0xFFD92D20);
        btnDel.setTextSize(17f);
        btnDel.setBackgroundResource(R.drawable.bg_btn_white);
        LinearLayout.LayoutParams dlp = new LinearLayout.LayoutParams(0, dp(48), 1f);
        dlp.setMarginStart(dp(12));
        btnDel.setLayoutParams(dlp);
        btnRow.addView(btnCancel);
        btnRow.addView(btnDel);
        c.addView(btnRow);
        confirmDialog = showScaledDialog(new AlertDialog.Builder(this).setView(c), 450);
        confirmDialog.setOnDismissListener(d -> confirmDialog = null);
        btnCancel.setOnClickListener(v -> {
            if (confirmDialog != null) confirmDialog.dismiss();
        });
        btnDel.setOnClickListener(v -> {
            if (confirmDialog != null) confirmDialog.dismiss();
            ros2.callRobotCommand("MAP:DEL:" + m.md5, (ok, msg2) ->
                    runOnUiThread(() -> {
                        toast(ok ? "已删除地图：" + m.name
                                : "删除失败：" + msg2);
                        if (ok) {
                            // 本地缓存跟随地图管理删除
                            deleteCachedMap(m.md5);
                            boolean wasHome = m.md5.equals(homeMapMd5);
                            if (wasHome) {
                                homeMapMd5 = null;
                                saveHomeMapMd5(null);
                                clearHomeMapCloud();
                            }
                            if (selectedMap != null && selectedMap.md5.equals(m.md5)) {
                                selectedMap = null;
                                if (mapImgBitmap != null) {
                                    mapImgBitmap = null;
                                    if (ivMapImgRef != null) ivMapImgRef.setImageDrawable(null);
                                }
                                if (tvMapDetail != null) tvMapDetail.setText("");
                            }
                            // 删除的是首页当前地图：自动切换到剩余地图首张
                            if (wasHome) {
                                MapItem next = null;
                                for (MapItem x : mapItems) {
                                    if (!x.md5.equals(m.md5)) { next = x; break; }
                                }
                                if (next != null) {
                                    selectMap(next);
                                    activateHomeMap(next);
                                }
                            }
                            loadMapList();
                        }
                    }));
        });
    }

    /** 「查看详情」：覆盖层下发选中地图点云（MAP:FILE:GET），与采集数据查看详情一致。 */
    private void showMapDetail() {
        if (selectedMap == null) {
            toast("请先在列表中选择地图");
            return;
        }
        final MapItem m = selectedMap;
        if (mapCloudProgress != null) {
            mapCloudProgress.setText("等待机载下发…");
            mapCloudProgress.setVisibility(View.VISIBLE);
        }
        if (mapCloudBar != null) mapCloudBar.setVisibility(View.GONE);
        if (mapCloudView != null) mapCloudView.setCloud(null, 0);
        mapDetailActive = true;
        if (mapCloudOverlay != null) mapCloudOverlay.setVisibility(View.VISIBLE);
        // 请求机载下发该地图的 1.5m 体素降采样点云（分块回传 /robot_app/cloud_file）
        ros2.callRobotCommand("MAP:FILE:GET:" + m.md5, (ok, msg) -> {
            if (!ok && mapCloudProgress != null) {
                runOnUiThread(() -> mapCloudProgress.setText("加载失败：" + msg));
            }
        });
    }

    private void hideMapDetail() {
        if (mapCloudOverlay != null) mapCloudOverlay.setVisibility(View.GONE);
        mapDetailActive = false;
    }

    /** 平台建图任务：查看任务并选择本地已建地图上传（同一本地地图可用于多个任务号）。 */
    private void showOfflineBuildTasksDialog() {
        if (ros2 == null || !ros2.isOnline()) {
            toast("链路未连接，无法读取平台建图任务");
            return;
        }
        ros2.callRobotCommand("BUILD:STORE:LIST", (ok, msg) -> runOnUiThread(() -> {
            if (!ok) {
                toast("读取平台建图任务失败：" + msg);
                return;
            }
            JSONArray arr;
            try {
                arr = new JSONArray(msg);
            } catch (Exception e) {
                toast("解析平台建图任务列表失败");
                return;
            }
            final List<JSONObject> entries = new ArrayList<>();
            final List<String> labelList = new ArrayList<>();
            for (int i = 0; i < arr.length(); i++) {
                JSONObject o = arr.optJSONObject(i);
                if (o == null || !"platform".equals(o.optString("source", ""))) continue;
                entries.add(o);
                String st = o.optString("status", "");
                String up = o.optString("upload_status", "");
                String state;
                if ("uploaded".equals(st) || "uploaded".equals(up)) {
                    state = "已上传平台（点击可重新选择本地地图上传）";
                } else if ("executing".equals(st)) {
                    state = "执行中";
                } else {
                    String bound = o.optString("assigned_map_name", "");
                    state = bound.isEmpty()
                            ? "待上传（点击选择本地地图上传）"
                            : "待上传（已绑定：" + bound + "，点击可更换）";
                }
                String err = o.optString("upload_error", "");
                if (!err.isEmpty() && !"uploaded".equals(st) && !"uploaded".equals(up)) {
                    state += " · " + err;
                }
                labelList.add(String.format(Locale.US, "%s\n%s · %s",
                        o.optString("map_name", o.optString("task_id", "")),
                        o.optString("task_id", ""), state));
            }
            if (entries.isEmpty()) {
                toast("暂无平台建图任务（平台下发 BuildMap 后显示）");
                return;
            }
            final CharSequence[] labels = labelList.toArray(new CharSequence[0]);
            new AlertDialog.Builder(this)
                    .setTitle("平台建图任务（选择本地地图上传）")
                    .setItems(labels, (d, which) -> onOfflineBuildTaskClick(entries.get(which)))
                    .setNegativeButton("关闭", null)
                    .show();
        }));
    }

    private void onOfflineBuildTaskClick(JSONObject o) {
        final String tid = o.optString("task_id", "");
        final String name = o.optString("map_name", tid);
        String st = o.optString("status", "");
        if (tid.isEmpty()) return;
        if ("executing".equals(st)) {
            toast("该任务正在执行中：" + name);
            return;
        }
        chooseLocalMapForTask(tid, name);
    }

    /** 拉取本地已归档地图列表，选择一张绑定到平台建图任务并上传。 */
    private void chooseLocalMapForTask(String tid, String taskName) {
        if (ros2 == null || !ros2.isOnline()) {
            toast("设备未连接，无法读取本地地图");
            return;
        }
        ros2.callRobotCommand("MAP:LIST", (ok, msg) -> runOnUiThread(() -> {
            if (!ok) {
                toast("读取本地地图失败：" + msg);
                return;
            }
            JSONArray arr;
            try {
                arr = new JSONArray(msg);
            } catch (Exception e) {
                toast("解析本地地图列表失败");
                return;
            }
            final List<String> md5List = new ArrayList<>();
            final List<String> nameList = new ArrayList<>();
            final List<String> labels = new ArrayList<>();
            for (int i = 0; i < arr.length(); i++) {
                JSONObject m = arr.optJSONObject(i);
                if (m == null) continue;
                String md5 = m.optString("md5", "");
                if (md5.isEmpty()) continue;
                String mname = m.optString("name", md5.substring(0, Math.min(8, md5.length())));
                long sz = m.optLong("pcd_size", 0);
                String created = m.optString("created", "");
                md5List.add(md5);
                nameList.add(mname);
                labels.add(String.format(Locale.US, "%s\n%s · %.2f MB",
                        mname, created, sz / 1048576.0));
            }
            if (md5List.isEmpty()) {
                toast("本地暂无已建地图，请先在地图管理建图");
                return;
            }
            new AlertDialog.Builder(this)
                    .setTitle("选择上传的本地地图（任务 " + taskName + "）")
                    .setItems(labels.toArray(new CharSequence[0]), (d, which) ->
                            confirmUploadLocalMap(tid, taskName, md5List.get(which), nameList.get(which)))
                    .setNegativeButton("取消", null)
                    .show();
        }));
    }

    private void confirmUploadLocalMap(String tid, String taskName, String md5, String mapName) {
        new AlertDialog.Builder(this)
                .setTitle("确认上传本地地图")
                .setMessage("任务：" + taskName + "\n任务号：" + tid
                        + "\n本地地图：" + mapName
                        + "\n\n将该地图上传到平台并绑定此任务号；同一张本地地图可重复用于多个任务号。")
                .setPositiveButton("上传", (d, w) -> sendAssignLocalMap(tid, md5, mapName))
                .setNegativeButton("取消", null)
                .show();
    }

    private void sendAssignLocalMap(String tid, String md5, String mapName) {
        ros2.callRobotCommand("BUILD:STORE:ASSIGN:" + tid + ":" + md5, (ok, msg) ->
                runOnUiThread(() -> {
                    if (!ok) {
                        toast("绑定上传失败：" + msg);
                        return;
                    }
                    toast("已选择地图 " + mapName + "，等待上传平台");
                    loadTasksFromDevice(true);
                }));
    }

    /** 更新建图按钮状态：未建图为「开始建图」，建图中为「停止建图」 */
    private void updateMapBuildButton() {
        if (btnMapBuild == null) return;
        btnMapBuild.setText(mapBuildActive ? "停止建图" : "开始建图");
        btnMapBuild.setBackgroundResource(mapBuildActive
                ? R.drawable.bg_btn_danger : R.drawable.bg_btn_primary);
    }

    private void setMapBuildActive(boolean active) {
        if (mapBuildActive == active) return;
        mapBuildActive = active;
        updateMapBuildButton();
    }

    /** 建图状态栏启动/停止中进度指示 */
    private void showMapStartProgress(boolean show) {
        if (mapStartProgress != null) {
            mapStartProgress.setVisibility(show ? View.VISIBLE : View.GONE);
        }
    }

    /** 进入地图页时同步机载建图状态（App 重启后可恢复停止按钮） */
    private void syncMapBuildStateFromDevice() {
        if (destroyFlag || ros2 == null || !ros2.isOnline()) return;
        ros2.callRobotCommand("MAP:STATUS", (ok, msg) -> runOnUiThread(() -> {
            if (destroyFlag || !ok) return;
            boolean running = msg != null && msg.contains("执行中");
            setMapBuildActive(running);
            if (running) {
                showMapStartProgress(false);
                if (tvMapStatus != null) tvMapStatus.setText("建图任务执行中…");
            }
        }));
    }

    /** 停止当前建图任务（MAP:STOP，机载中止采集/保存并回传 CANCELED 事件）。 */
    private void stopMapBuild() {
        if (ros2 == null || !ros2.isOnline()) {
            toast("链路未连接，无法停止建图");
            return;
        }
        if (tvMapStatus != null) tvMapStatus.setText("正在停止建图…");
        showMapStartProgress(true);
        ros2.callRobotCommand("MAP:STOP", (ok, msg) -> runOnUiThread(() -> {
            if (ok) {
                if (tvMapStatus != null) tvMapStatus.setText("正在结束建图并处理点云…");
                toast("已结束建图，正在保存…");
            } else {
                showMapStartProgress(false);
                if (tvMapStatus != null) tvMapStatus.setText("停止建图失败：" + msg);
                toast("停止建图失败：" + msg);
                syncMapBuildStateFromDevice();
            }
        }));
    }

    /** 发起建图任务（MAP:START[:<名称>]，机载受理后事件经 /robot_app/task_event 回传）。 */
    private void startMapBuild() {
        if (mapBuilding) {
            toast("建图指令已发出，请等待机载响应");
            return;
        }
        if (ros2 == null || !ros2.isOnline()) {
            toast("链路未连接，无法发起建图");
            return;
        }
        String name = etMapName.getText() == null ? "" : etMapName.getText().toString().trim();
        mapBuildName = name;
        mapBuilding = true;
        if (tvMapStatus != null) tvMapStatus.setText("正在启动建图服务…");
        showMapStartProgress(true);
        final String cmd = name.isEmpty() ? "MAP:START" : "MAP:START:" + name;
        ros2.callRobotCommand(cmd, (ok, msg) -> runOnUiThread(() -> {
            mapBuilding = false;
            if (ok) setMapBuildActive(true);
            if (tvMapStatus != null) {
                tvMapStatus.setText(ok ? "建图任务已受理，正在启动采集服务…"
                        : "建图发起失败：" + msg);
            }
            if (!ok) showMapStartProgress(false);
            toast(ok ? "建图任务已发起" : "建图发起失败：" + msg);
            if (!ok) syncMapBuildStateFromDevice();
        }));
    }

    /** 拉取机载地图列表（MAP:LIST，map.json 元信息 JSON 数组）。 */
    private void loadMapList() {
        if (destroyFlag || ros2 == null) return;
        ros2.callRobotCommand("MAP:LIST", (ok, msg) -> runOnUiThread(() -> {
            if (destroyFlag) return;
            if (!ok) {
                toast("地图列表加载失败：" + msg);
                return;
            }
            List<MapItem> list = new ArrayList<>();
            try {
                JSONArray arr = new JSONArray(msg);
                for (int i = 0; i < arr.length(); i++) {
                    list.add(new MapItem(arr.getJSONObject(i)));
                }
            } catch (Exception e) {
                toast("地图列表解析失败：" + e.getMessage());
            }
            mapItems.clear();
            mapItems.addAll(list);
            mapAdapter.submit(mapItems);
            if (mapTvSummary != null) {
                mapTvSummary.setText("共 " + mapItems.size() + " 张");
            }
            // 同步首页点云与本地缓存：跟随机载当前默认地图，清理已删除地图的缓存
            syncHomeMapFromList();
            pruneMapCache();
            // 同步选中态：原选中项在新列表中找回，否则优先选中当前默认地图
            MapItem keep = null;
            if (selectedMap != null) {
                for (MapItem m : mapItems) {
                    if (m.md5.equals(selectedMap.md5)) { keep = m; break; }
                }
            }
            if (keep == null) {
                for (MapItem m : mapItems) {
                    if (m.active) { keep = m; break; }
                }
            }
            if (keep == null && !mapItems.isEmpty()) keep = mapItems.get(0);
            if (keep != null) {
                selectMap(keep);
            } else {
                selectedMap = null;
                mapAdapter.setSelectedId(null);
                if (ivMapImgRef != null) ivMapImgRef.setImageDrawable(null);
                if (tvMapImgStateRef != null) tvMapImgStateRef.setVisibility(View.VISIBLE);
                if (tvMapDetail != null) tvMapDetail.setText("暂无地图，请先发起建图");
            }
        }));
    }

    /** 选中地图：刷新详情栏并请求机载下发栅格图（MAP:IMG:<md5>）。 */
    private void selectMap(MapItem m) {
        selectedMap = m;
        mapAdapter.setSelectedId(m.md5);
        mapImgBitmap = null;
        if (ivMapImgRef != null) ivMapImgRef.setImageDrawable(null);
        if (tvMapImgStateRef != null) {
            tvMapImgStateRef.setVisibility(View.VISIBLE);
            tvMapImgStateRef.setText(m.jpgSize > 0 ? "等待机载下发栅格图…" : "该地图无栅格图");
        }
        if (tvMapDetail != null) {
            StringBuilder sb = new StringBuilder();
            if (m.hasOrigin) {
                sb.append("原点信息：ENU (0.0, 0.0, 0.0) → 图像像素 (")
                  .append(String.format(Locale.US, "%.1f", m.originCol)).append(", ")
                  .append(String.format(Locale.US, "%.1f", m.originRow))
                  .append(")（col 从左到右，row 从下到上，图中圆点标注）");
            } else {
                sb.append("原点信息：无");
            }
            tvMapDetail.setText(sb.toString());
        }
        if (m.jpgSize > 0) {
            ros2.callRobotCommand("MAP:IMG:" + m.md5, (ok, msg) -> runOnUiThread(() -> {
                if (!ok && selectedMap == m && tvMapImgStateRef != null) {
                    tvMapImgStateRef.setVisibility(View.VISIBLE);
                    tvMapImgStateRef.setText("栅格图加载失败：" + msg);
                }
            }));
        }
    }

    /** 用 App 本地累积的实时点云立即重绘各视图（直订 /lio/cloud_world/web_processed，不再向机载轮询） */
    private void redrawRealtimeClouds() {
        onGridPcdLoaded(lastLiveCloudXyz, lastLiveCloudCount);
    }

    /** 清空实时点云相关视图缓存（每次建图结束/新开始都从空白开始，不保留上一轮点云） */
    private void clearRealtimePointClouds() {
        lastLiveCloudXyz = null;
        lastLiveCloudCount = 0;
        if (ros2 != null) ros2.clearRawCloud();
        if (mapLiveCloud != null) mapLiveCloud.setCloud(null, 0);
        if (execCloud != null) execCloud.setCloud(null, 0);
        if (consoleLiveCloud != null) consoleLiveCloud.setCloud(null, 0);
        if (miniLiveCloud != null) miniLiveCloud.setCloud(null, 0);
        if (mapLiveInfo != null && mapLiveOverlay != null
                && mapLiveOverlay.getVisibility() == View.VISIBLE) {
            mapLiveInfo.setText("暂无数据");
        }
        refreshAllZPanels();
    }

    /** 建图任务事件（taskId 前缀 map_）→ 更新状态栏文字；建图完成后刷新地图列表。 */
    private void syncMapBuildStatus(String event, String message) {
        if (tvMapStatus == null) return;
        switch (event) {
            case "STARTED":
                setMapBuildActive(true);
                showMapStartProgress(message != null && message.contains("启动"));
                tvMapStatus.setText(message == null || message.isEmpty()
                        ? "建图任务已开始，正在启动建图服务…" : message);
                clearRealtimePointClouds();
                // 新一轮建图开始：清空上一轮遗留标记，避免与上次任务混淆
                if (!mapMarkPicked.isEmpty()) {
                    mapMarkPicked.clear();
                    syncMapWpWaypoints();
                    refreshMapMarkInfo();
                }
                mapMarkTaskGenerated = false;
                mapMarkTaskId = null;
                break;
            case "IN_PROGRESS":
                setMapBuildActive(true);
                showMapStartProgress(message != null && message.contains("启动"));
                tvMapStatus.setText(message == null || message.isEmpty()
                        ? "建图进行中…" : message);
                break;
            case "COMPLETED": {
                setMapBuildActive(false);
                showMapStartProgress(false);
                boolean testOnly = message != null && message.contains("未填写地图名称");
                tvMapStatus.setText(testOnly
                        ? "建图测试完成（未保存地图）"
                        : "建图完成"
                        + (message == null || message.isEmpty() ? "" : "：" + message));
                loadMapList();
                if (!testOnly) {
                    if (!mapMarkPicked.isEmpty() && !mapMarkTaskGenerated) {
                        generateTaskFromMapMarks(false);
                    } else if (mapMarkTaskGenerated && mapMarkTaskId != null) {
                        // 建图完成前生成的任务落在了旧默认地图目录；默认点云已切换到新地图，
                        // 需重新保存到新地图目录，避免打开任务管理 TASKS:LOAD 后看不到
                        TaskItem marked = store.findTask(mapMarkTaskId);
                        if (marked != null) {
                            saveTaskToDevice(marked, null);
                            if (ros2 != null) {
                                ros2.callRobotCommand("TASK:SAVE:" + marked.toJson().toString(), null);
                            }
                        }
                    }
                }
                clearRealtimePointClouds();
                break;
            }
            case "ABORTED":
            case "CANCELED":
            case "REJECTED":
                setMapBuildActive(false);
                showMapStartProgress(false);
                tvMapStatus.setText("建图任务结束："
                        + (message == null || message.isEmpty() ? event : message));
                clearRealtimePointClouds();
                break;
            default:
                break;
        }
    }

    /* ---------------- 页面切换 ---------------- */

    private void showPage(int target) {
        page = target;
        pageConsole.setVisibility(target == PAGE_CONSOLE ? View.VISIBLE : View.GONE);
        pageTasks.setVisibility(target == PAGE_TASKS ? View.VISIBLE : View.GONE);
        pageMedia.setVisibility(target == PAGE_MEDIA ? View.VISIBLE : View.GONE);
        pageMaps.setVisibility(target == PAGE_MAPS ? View.VISIBLE : View.GONE);
        // 切换页面时关闭属于其它页面的覆盖层，避免返回后残留
        if (target != PAGE_TASKS) {
            if (quickOverlay.getVisibility() == View.VISIBLE) hideQuickTask();
            if (execOverlay.getVisibility() == View.VISIBLE) hideExec();
        }
        if (target != PAGE_MEDIA && cloudOverlay.getVisibility() == View.VISIBLE) hideCloudDetail();
        // 离开地图管理页时关闭实时点云/标记航点/地图详情覆盖层并停止定时拉取
        if (target != PAGE_MAPS) {
            if (mapLiveOverlay != null && mapLiveOverlay.getVisibility() == View.VISIBLE) {
                hideMapLiveCloud();
            }
            if (mapCloudOverlay != null && mapCloudOverlay.getVisibility() == View.VISIBLE) {
                hideMapDetail();
            }
            if (mapImgViewer != null && mapImgViewer.getVisibility() == View.VISIBLE) {
                mapImgViewer.setVisibility(View.GONE);
            }
        }
        btnTasks.setBackgroundResource(target == PAGE_TASKS ? R.drawable.bg_btn_primary : R.drawable.bg_chip);
        btnMedia.setBackgroundResource(target == PAGE_MEDIA ? R.drawable.bg_btn_primary : R.drawable.bg_chip);
        btnMaps.setBackgroundResource(target == PAGE_MAPS ? R.drawable.bg_btn_primary : R.drawable.bg_chip);
        // 地图管理入口：所有页面均显示（顶部布局已压缩以完整显示）
        btnMaps.setVisibility(View.VISIBLE);
        // 顶栏的画面/地图/实时点云/手动模式按钮在所有页面常驻显示（点击画面类按钮自动回控制台对应视图）
        btnViewCam.setVisibility(View.VISIBLE);
        btnViewMap.setVisibility(View.VISIBLE);
        btnViewLive.setVisibility(View.VISIBLE);
        btnMode.setVisibility(View.VISIBLE);
        if (target == PAGE_TASKS) refreshTasks();
        if (target == PAGE_MAPS) {
            loadMapList();
            syncMapBuildStateFromDevice();
        }
        if (target == PAGE_MEDIA) {
            loadCloudsFromDevice(false);
            refreshMedia();
        }
        updateMapControlsVisibility();
    }

    /** 依次关闭当前页面上的覆盖层；关闭了任一覆盖层返回 true（顶栏返回与物理返回共用） */
    private boolean handleOverlayBack() {
        if (quickOverlay.getVisibility() == View.VISIBLE) {
            hideQuickTask();
            return true;
        }
        if (mapLiveOverlay != null && mapLiveOverlay.getVisibility() == View.VISIBLE) {
            hideMapLiveCloud();
            return true;
        }
        if (mapImgViewer != null && mapImgViewer.getVisibility() == View.VISIBLE) {
            mapImgViewer.setVisibility(View.GONE);
            return true;
        }
        if (cloudOverlay.getVisibility() == View.VISIBLE) {
            hideCloudDetail();
            return true;
        }
        if (mapCloudOverlay != null && mapCloudOverlay.getVisibility() == View.VISIBLE) {
            hideMapDetail();
            return true;
        }
        if (execOverlay.getVisibility() == View.VISIBLE) {
            hideExec();
            return true;
        }
        return false;
    }

    private void setupBackHandler() {
        getOnBackPressedDispatcher().addCallback(this, new OnBackPressedCallback(true) {
            @Override
            public void handleOnBackPressed() {
                if (handleOverlayBack()) return;
                if (page == PAGE_MAPS) {
                    showPage(PAGE_TASKS);
                    return;
                }
                if (page != PAGE_CONSOLE) {
                    showPage(PAGE_CONSOLE);
                    return;
                }
                long now = System.currentTimeMillis();
                if (now - lastBackAt < 2000) {
                    finish();
                } else {
                    lastBackAt = now;
                    toast("再按一次返回退出应用");
                }
            }
        });
    }
    /* ---------------- ROS2 回调 ---------------- */

    @Override
    public void onTelemetry(Telemetry t) {
        runOnUiThread(() -> {
            if (destroyFlag || t == null) return;
            latestTelemetry = t;
            tvAlt.setText(String.format(Locale.US, "%.1fm", t.altitude));
            tvDist.setText(String.format(Locale.US, "%.0fm", t.distance));
            tvSpeed.setText(String.format(Locale.US, "%.1fm/s", t.speed));
            tvHeading.setText(String.format(Locale.US, "%.0f°", t.heading));
            tvBattery.setText(String.format(Locale.US, "%.0f%%", t.batteryPercent));
            // X/Y 显示 /pcl_pose（SLAM 定位，robot_app_service 转发），未定位时显示占位
            if (!Float.isNaN(t.posX) && !Float.isNaN(t.posY)) {
                tvCoord.setText(String.format(Locale.US, "X: %.2fm, Y: %.2fm", t.posX, t.posY));
            } else {
                tvCoord.setText("坐标：—");
            }
            btnTakeoff.setText(t.flying ? R.string.land : R.string.takeoff);
            refreshTeleServiceStatus();
            if (quickEgoBtn != null) {
                boolean canOp = !simMode && !quickEgoBusy && isDisarmed();
                quickEgoBtn.setEnabled(canOp);
                quickEgoBtn.setAlpha(canOp ? 1f : 0.45f);
            }

            execMap.setDevicePositionMeters(t.posX, t.posY, t.altitude, t.heading, "Uav");
            cloudMap.setDevicePositionMeters(t.posX, t.posY, t.altitude, t.heading, "Uav");
            if (miniCloudMap != null) {
                miniCloudMap.setDevicePositionMeters(t.posX, t.posY, t.altitude, t.heading, "Uav");
            }
            if (quickTaskMap != null) applyQuickTaskTelemetry(t);
            if (consoleLiveCloud != null) {
                consoleLiveCloud.setDevicePositionMeters(t.posX, t.posY, t.altitude, t.heading, "Uav");
            }
            if (miniLiveCloud != null) {
                miniLiveCloud.setDevicePositionMeters(t.posX, t.posY, t.altitude, t.heading, "Uav");
            }
            if (mapLiveCloud != null) {
                mapLiveCloud.setDevicePositionMeters(t.posX, t.posY, t.altitude, t.heading, "Uav");
            }
            if (flyMap != null) flyMap.setDevicePosition(t.mapX, t.mapY, t.heading, "Uav");
            if (miniFlyMap != null) miniFlyMap.setDevicePosition(t.mapX, t.mapY, t.heading, "Uav");
            if (!Float.isNaN(t.posX) && !Float.isNaN(t.posY)) {
                appendFlightTrail(t.posX, t.posY, t.altitude);
            }
        });
    }

    /** 累积本机实际飞行轨迹（0.5m 去重、最多 600 点，每点带高度），叠加到点云地图 */
    private void appendFlightTrail(float x, float y, float z) {
        if (!Float.isNaN(lastTrailX)) {
            double dx = x - lastTrailX, dy = y - lastTrailY;
            if (dx * dx + dy * dy < 0.25) return;
        }
        lastTrailX = x;
        lastTrailY = y;
        trailXs.add(x);
        trailYs.add(y);
        trailZs.add(Float.isNaN(z) ? 0f : z);
        if (trailXs.size() > 600) {
            trailXs.remove(0);
            trailYs.remove(0);
            trailZs.remove(0);
        }
        int n = trailXs.size();
        float[] xs = new float[n];
        float[] ys = new float[n];
        float[] zs = new float[n];
        for (int i = 0; i < n; i++) {
            xs[i] = trailXs.get(i);
            ys[i] = trailYs.get(i);
            zs[i] = trailZs.get(i);
        }
        cloudMap.setFlightTrail(xs, ys, zs);
        if (consoleLiveCloud != null) consoleLiveCloud.setFlightTrail(xs, ys, zs);
        if (miniLiveCloud != null) miniLiveCloud.setFlightTrail(xs, ys, zs);
        if (mapLiveCloud != null) mapLiveCloud.setFlightTrail(xs, ys, zs);
        // 任务详情地图不叠加实际飞行轨迹（黄色线）
    }

    /** 清空实际飞行轨迹与规划轨迹（退出 ego_planner / 建图开始或结束时调用） */
    private void clearEgoRouteOnViews() {
        trailXs.clear();
        trailYs.clear();
        trailZs.clear();
        lastTrailX = Float.NaN;
        lastTrailY = Float.NaN;
        if (cloudMap != null) {
            cloudMap.setFlightTrail(null, null);
            cloudMap.setPlanPath(null, null);
        }
        if (execMap != null) {
            execMap.setFlightTrail(null, null);
            execMap.setPlanPath(null, null);
        }
        if (consoleLiveCloud != null) {
            consoleLiveCloud.setFlightTrail(null, null);
            consoleLiveCloud.setPlanPath(null, null);
        }
        if (miniLiveCloud != null) {
            miniLiveCloud.setFlightTrail(null, null);
            miniLiveCloud.setPlanPath(null, null);
        }
        if (mapLiveCloud != null) {
            mapLiveCloud.setFlightTrail(null, null);
            mapLiveCloud.setPlanPath(null, null);
        }
        if (execCloud != null) execCloud.setPlanPath(null, null);
    }

    /** /robot_app/plan_path 规划轨迹采样点（含高度）：叠加到点云地图/执行详情地图及实时点云页 */
    @Override
    public void onPlanPath(float[] xs, float[] ys, float[] zs, int trajId) {
        runOnUiThread(() -> {
            if (destroyFlag) return;
            // 旧版服务端只下发 [x,y]（或 z 全为 0）时，用当前飞行高度近似，避免规划航线贴在地面
            boolean needAltFallback = zs == null;
            if (!needAltFallback && zs.length > 0 && latestTelemetry != null
                    && !Float.isNaN(latestTelemetry.altitude)
                    && Math.abs(latestTelemetry.altitude) > 0.5f) {
                boolean allGround = true;
                for (float z : zs) {
                    if (!Float.isNaN(z) && Math.abs(z) > 0.05f) { allGround = false; break; }
                }
                needAltFallback = allGround;
            }
            float[] useZs = zs;
            if (needAltFallback && xs != null && latestTelemetry != null
                    && !Float.isNaN(latestTelemetry.altitude)
                    && !Float.isInfinite(latestTelemetry.altitude)
                    && Math.abs(latestTelemetry.altitude) > 0.05f) {
                useZs = new float[xs.length];
                java.util.Arrays.fill(useZs, latestTelemetry.altitude);
            }
            cloudMap.setPlanPath(xs, ys, useZs);
            if (execMap != null) execMap.setPlanPath(xs, ys, useZs);
            if (consoleLiveCloud != null) consoleLiveCloud.setPlanPath(xs, ys, useZs);
            if (miniLiveCloud != null) miniLiveCloud.setPlanPath(xs, ys, useZs);
            if (mapLiveCloud != null) mapLiveCloud.setPlanPath(xs, ys, useZs);
            if (execCloud != null) execCloud.setPlanPath(xs, ys, useZs);
        });
    }

    @Override
    public void onServiceState(String unit, int state) {
        final String unitName = unit;
        final int stateRaw = state;
        runOnUiThread(() -> {
            if ("sim".equals(unitName)) {
                boolean sim = stateRaw == 1;
                if (sim != simMode) {
                    simMode = sim;
                    refreshServiceButtons();
                    if (quickEgoStatus != null || quickEgoBtn != null) {
                        if (simMode) applyQuickEgoUi(1, null);
                        else refreshQuickEgoStatus();
                    }
                }
                return;
            }
            int code = (simMode && "ego_planner".equals(unitName)) ? 1 : stateRaw;
            Integer prevCode = serviceCodes.get(unitName);
            serviceCodes.put(unitName, code);
            boolean running = isServiceActive(code);
            Boolean prev = serviceRunning.put(unit, running);
            refreshServiceButtons();
            boolean was = prev != null && prev;
            // 退出 ego_planner 或建图服务开始/停止时清空黄色飞行轨迹与规划轨迹
            if ("build_map_drone".equals(unit) && was != running) {
                clearEgoRouteOnViews();
                // 建图启停脚本会改写 PX4 CP_DIST（启动约 30s 后开 1m，停止时关 -1），同步显示
                syncAvoidConfigFromDevice();
                if (running) {
                    ui.postDelayed(() -> {
                        if (!destroyFlag) syncAvoidConfigFromDevice();
                    }, 35000);
                }
            } else if ("ego_planner".equals(unit) && was && !running) {
                clearEgoRouteOnViews();
            }
            // 现场建任务弹窗 ego_planner 状态随 service_state 自动刷新（含启动中/停止中进度）
            if ("ego_planner".equals(unit) && !quickEgoBusy
                    && (quickEgoStatus != null || quickEgoBtn != null)) {
                applyQuickEgoUi(code, null);
            }
            // 导航服务就绪（进入 code==1）时同步一次机身实际避障参数，避免显示旧配置值
            if ("ego_planner".equals(unit) && code == 1
                    && (prevCode == null || prevCode != 1)) {
                syncAvoidConfigFromDevice();
            }
        });
    }

    /** /robot_app/pcd_map 分块接收进度：无地图时地图区中央显示进度条，已有地图刷新时顶部叠加 */
    @Override
    public void onPcdMapProgress(int received, int total) {
        runOnUiThread(() -> {
            if (destroyFlag || total <= 0) return;
            cloudMap.setPcdProgress(received, total);
            if (quickTaskMap != null) quickTaskMap.setPcdProgress(received, total);
        });
    }

    @Override
    public void onPcdMapLoaded(float[] xyz, int count) {
        runOnUiThread(() -> {
            if (destroyFlag) return;
            applyHomeCloud(xyz, count);
            cacheHomeMapAsync(homeMapMd5, xyz, count);
        });
    }

    /** 应用首页地图点云（同时同步现场建任务/执行详情默认地图） */
    private void applyHomeCloud(float[] xyz, int count) {
        lastPcdCloud = count > 0 ? xyz : null;
        lastPcdCount = count;
        cloudMap.setCloud(xyz, count);
        if (miniCloudMap != null) miniCloudMap.setCloud(xyz, count);
        if (!execMapTaskMapActive) execMap.setCloud(xyz, count);
        if (quickTaskMap != null) quickTaskMap.setCloud(xyz, count);
        syncMapZClipToOthers();
        refreshAllZPanels();
    }

    private void clearHomeMapCloud() {
        lastPcdCloud = null;
        lastPcdCount = 0;
        cloudMap.setCloud(null, 0);
        if (miniCloudMap != null) miniCloudMap.setCloud(null, 0);
        if (!execMapTaskMapActive) execMap.setCloud(null, 0);
        if (quickTaskMap != null) quickTaskMap.setCloud(null, 0);
        syncMapZClipToOthers();
        refreshAllZPanels();
    }

    // ---------------- 首页点云地图本地缓存 / 切换 / 随地图删除 ----------------

    private File mapCacheFile(String md5) {
        return new File(new File(getFilesDir(), MAP_CACHE_DIR), md5 + ".bin");
    }

    private void saveHomeMapMd5(String md5) {
        SharedPreferences sp = getSharedPreferences(MAP_CACHE_PREF, MODE_PRIVATE);
        if (md5 == null || md5.isEmpty()) {
            sp.edit().remove("current_md5").apply();
        } else {
            sp.edit().putString("current_md5", md5.toLowerCase(Locale.US)).apply();
        }
    }

    /** App 启动时优先加载本地缓存的首页点云地图（离线可用，等待机载刷新后再覆盖）。 */
    private void restoreHomeMapCache() {
        SharedPreferences sp = getSharedPreferences(MAP_CACHE_PREF, MODE_PRIVATE);
        String md5 = sp.getString("current_md5", "");
        if (md5 == null || !md5.matches("[0-9a-fA-F]{32}")) return;
        homeMapMd5 = md5.toLowerCase(Locale.US);
        loadCachedHomeMap(homeMapMd5);
    }

    /** 读取本地缓存点云并渲染到首页地图；文件不存在返回 false。 */
    private boolean loadCachedHomeMap(String md5) {
        if (md5 == null || !md5.matches("[0-9a-fA-F]{32}")) return false;
        final String key = md5.toLowerCase(Locale.US);
        final File f = mapCacheFile(key);
        if (!f.isFile() || f.length() < 4) return false;
        new Thread(() -> {
            float[] xyz = null;
            int count = 0;
            try (DataInputStream in = new DataInputStream(
                    new BufferedInputStream(new FileInputStream(f)))) {
                int n = in.readInt();
                if (n > 0 && n <= 2000000) {
                    float[] arr = new float[n * 3];
                    for (int i = 0; i < arr.length; i++) arr[i] = in.readFloat();
                    xyz = arr;
                    count = n;
                }
            } catch (Exception e) {
                xyz = null;
                count = 0;
            }
            final float[] fxyz = xyz;
            final int fcount = count;
            runOnUiThread(() -> {
                if (destroyFlag) return;
                if (homeMapMd5 == null || !homeMapMd5.equals(key)) return;
                if (fxyz != null && fcount > 0) {
                    applyHomeCloud(fxyz, fcount);
                }
            });
        }, "load-home-map-cache").start();
        return true;
    }

    /** 将首页收到的点云按地图 MD5 写入本地缓存（后台线程）。 */
    private void cacheHomeMapAsync(String md5, float[] xyz, int count) {
        if (md5 == null || !md5.matches("[0-9a-fA-F]{32}") || xyz == null || count <= 0) return;
        final String key = md5.toLowerCase(Locale.US);
        final float[] data = xyz;
        final int n = count;
        new Thread(() -> {
            File dir = new File(getFilesDir(), MAP_CACHE_DIR);
            if (!dir.exists() && !dir.mkdirs()) return;
            File tmp = new File(dir, key + ".bin.tmp");
            File dst = new File(dir, key + ".bin");
            try (DataOutputStream out = new DataOutputStream(
                    new BufferedOutputStream(new FileOutputStream(tmp)))) {
                out.writeInt(n);
                int total = Math.min(n * 3, data.length);
                for (int i = 0; i < total; i++) out.writeFloat(data[i]);
                out.flush();
            } catch (Exception e) {
                tmp.delete();
                return;
            }
            if (dst.exists()) dst.delete();
            if (!tmp.renameTo(dst)) tmp.delete();
        }, "cache-home-map").start();
    }

    private void deleteCachedMap(String md5) {
        if (md5 == null || md5.isEmpty()) return;
        File dir = new File(getFilesDir(), MAP_CACHE_DIR);
        mapCacheFile(md5).delete();
        new File(dir, md5 + ".bin.tmp").delete();
    }

    /** 地图列表变化后删除已不在机载地图列表中的本地缓存（跟随地图管理删除）。 */
    private void pruneMapCache() {
        final Set<String> valid = new HashSet<>();
        for (MapItem m : mapItems) {
            if (m.md5 != null) valid.add(m.md5.toLowerCase(Locale.US));
        }
        new Thread(() -> {
            File dir = new File(getFilesDir(), MAP_CACHE_DIR);
            File[] files = dir.listFiles();
            if (files == null) return;
            for (File f : files) {
                String n = f.getName();
                if (n.endsWith(".bin")) {
                    String key = n.substring(0, n.length() - 4).toLowerCase(Locale.US);
                    if (!valid.contains(key)) f.delete();
                } else if (n.endsWith(".tmp")) {
                    f.delete();
                }
            }
        }, "prune-map-cache").start();
    }

    /** 机载地图列表返回后，同步首页当前地图与本地缓存。 */
    private void syncHomeMapFromList() {
        MapItem active = null;
        for (MapItem m : mapItems) {
            if (m.active) { active = m; break; }
        }
        if (active == null) {
            if (mapItems.isEmpty()) {
                homeMapMd5 = null;
                saveHomeMapMd5(null);
                clearHomeMapCloud();
            }
            return;
        }
        String target = active.md5.toLowerCase(Locale.US);
        boolean changed = homeMapMd5 != null && !homeMapMd5.equals(target);
        String previous = homeMapMd5;
        homeMapMd5 = target;
        saveHomeMapMd5(target);
        if (loadCachedHomeMap(target)) return;
        if (changed) {
            // 切换了默认地图且暂无新缓存：先清空旧图，等待机载下发后缓存
            clearHomeMapCloud();
        } else if (lastPcdCloud != null && lastPcdCount > 0
                && (previous == null || previous.equals(target))) {
            // 启动时 pcd_map 先到、地图列表后到：补写缓存
            cacheHomeMapAsync(target, lastPcdCloud, lastPcdCount);
        }
    }

    /** 地图管理点击某一项：切换到该地图作为首页点云地图并更新本地缓存。 */
    private void onMapItemClicked(MapItem m) {
        selectMap(m);
        activateHomeMap(m);
    }

    private void activateHomeMap(MapItem m) {
        if (m == null) return;
        final String old = homeMapMd5;
        final String target = m.md5.toLowerCase(Locale.US);
        homeMapMd5 = target;
        saveHomeMapMd5(target);
        boolean hasCache = loadCachedHomeMap(target);
        if (!hasCache) clearHomeMapCloud();
        if (ros2 == null || !online) {
            toast(hasCache ? "离线显示本地缓存点云：" + m.name
                    : "离线且该地图暂无本地缓存");
            return;
        }
        ros2.callRobotCommand("MAP:SELECT:" + target, (ok, msg) -> runOnUiThread(() -> {
            if (ok) {
                toast("首页点云地图已切换：" + m.name);
            } else {
                toast("切换点云地图失败：" + msg);
                if (homeMapMd5 != null && homeMapMd5.equals(target)) {
                    homeMapMd5 = old;
                    saveHomeMapMd5(old);
                    if (old != null && !loadCachedHomeMap(old)) clearHomeMapCloud();
                }
            }
        }));
    }

    /** /robot_app/grid_pcd 汇齐后的已采点云：填充执行详情「已采点云」页签与地图管理实时点云 */
    @Override
    public void onGridPcdLoaded(float[] xyz, int count) {
        runOnUiThread(() -> {
            if (destroyFlag) return;
            lastLiveCloudXyz = xyz;
            lastLiveCloudCount = count;
            execCloud.setCloud(xyz, count);
            if (consoleLiveCloud != null) consoleLiveCloud.setCloud(xyz, count);
            if (miniLiveCloud != null) miniLiveCloud.setCloud(xyz, count);
            if (consoleLiveCloud != null && count > 0) {
                syncCloudZToLive();
                syncMapWpWaypoints();
            }
            if (mapLiveOverlay != null
                    && mapLiveOverlay.getVisibility() == View.VISIBLE) {
                // 空数据时保留上一次点云与当前缩放视角，避免定时刷新导致画面/缩放复位
                if (count > 0) mapLiveCloud.setCloud(xyz, count);
                syncCloudZToLive();
                syncMapWpWaypoints();
                if (mapLiveInfo != null) {
                    mapLiveInfo.setText(count > 0
                            ? count + " 点 · " + new SimpleDateFormat("HH:mm:ss", Locale.US)
                            .format(new Date()) + " 刷新"
                            : "暂无数据");
                }
            }
            if (count > 0) {
                execCloudInfo.setText("机载当前实时点云：" + count + " 点 · "
                        + new SimpleDateFormat("HH:mm:ss", Locale.US).format(new Date()) + " 刷新");
            } else {
                execCloudInfo.setText("机载当前实时点云：暂无数据");
            }
            refreshAllZPanels();
        });
    }

    /** /robot_app/cloud_file 分块接收进度：更新点云详情弹框进度 */
    @Override
    public void onCloudFileProgress(int received, int total) {
        runOnUiThread(() -> {
            if (destroyFlag || total <= 0) return;
            int pct = received * 100 / total;
            if (cloudDetailActive && cloudDetailProgress != null) {
                cloudDetailProgress.setText("接收中：" + received + "/" + total + " 块（" + pct + "%）");
                cloudDetailBar.setMax(total);
                cloudDetailBar.setProgress(received);
                cloudDetailBar.setVisibility(View.VISIBLE);
            }
            if (mapDetailActive && mapCloudProgress != null) {
                mapCloudProgress.setText("接收中：" + received + "/" + total + " 块（" + pct + "%）");
                mapCloudBar.setMax(total);
                mapCloudBar.setProgress(received);
                mapCloudBar.setVisibility(View.VISIBLE);
            }
            if (execMapTaskMapActive && execMap != null) {
                execMap.setPcdProgress(received, total);
            }
        });
    }

    /** /robot_app/cloud_file 汇齐后的 1.5m 降采样点云：渲染到点云详情覆盖层（成功后隐藏点数标注） */
    @Override
    public void onCloudFileLoaded(float[] xyz, int count) {
        runOnUiThread(() -> {
            if (destroyFlag) return;
            if (cloudDetailActive) {
                cloudDetailView.setCloud(xyz, count);
                cloudDetailBar.setVisibility(View.GONE);
                if (count > 0) {
                    cloudDetailProgress.setVisibility(View.GONE);
                } else {
                    cloudDetailProgress.setText("点云数据为空");
                }
            }
            if (mapDetailActive) {
                mapCloudView.setCloud(xyz, count);
                mapCloudBar.setVisibility(View.GONE);
                if (count > 0) {
                    mapCloudProgress.setVisibility(View.GONE);
                } else {
                    mapCloudProgress.setText("点云数据为空");
                }
            }
            if (execMapTaskMapActive) {
                execMapTaskMapActive = false;
                if (count > 0) {
                    execMap.setCloud(xyz, count);
                } else {
                    execMap.setCloud(lastPcdCloud, lastPcdCount);
                    toast("任务关联地图点云为空");
                }
                syncMapZClipToOthers();
                refreshAllZPanels();
            }
        });
    }

    /** /robot_app/map_img 栅格地图下发完成：当前选中地图一致时渲染到详情栏。 */
    @Override
    public void onMapImage(String md5, byte[] jpg) {
        runOnUiThread(() -> {
            if (destroyFlag || ivMapImgRef == null || tvMapImgStateRef == null) return;
            if (selectedMap == null || md5 == null || !md5.equals(selectedMap.md5)) return;
            android.graphics.Bitmap bmp = BitmapFactory.decodeByteArray(jpg, 0, jpg.length);
            if (bmp != null) {
                mapImgBitmap = bmp;
                ivMapImgRef.setImageBitmap(bmp);
                tvMapImgStateRef.setVisibility(View.GONE);
            } else {
                mapImgBitmap = null;
                tvMapImgStateRef.setVisibility(View.VISIBLE);
                tvMapImgStateRef.setText("栅格图解码失败");
            }
        });
    }

    @Override
    public void onMissionEvent(String json) {
        runOnUiThread(() -> {
            String trimmed = json == null ? "" : json.trim();
            if (!trimmed.startsWith("{")) return;
            try {
                JSONObject o = new JSONObject(trimmed);
                String event = o.optString("event", "");
                String taskId = o.optString("task_id", "");
                String message = o.optString("message", "");
                if (event.isEmpty()) return;
                if ("EV_DRIFT".equals(event)) {
                    handleEvDrift(true, o.optString("reason", message));
                } else if ("EV_DRIFT_CLEARED".equals(event)) {
                    handleEvDrift(false, "");
                }
                TaskItem task = store.findTask(taskId);
                if (task != null) {
                    String e = event.toLowerCase(Locale.US);
                    if (e.contains("complete") || e.contains("finish") || e.contains("done")) {
                        task.status = "已完成";
                    } else if (e.contains("error") || e.contains("fail")) {
                        task.status = "异常";
                    } else if (e.contains("start")) {
                        task.status = "执行中";
                    } else if (e.contains("pause")) {
                        task.paused = true;
                    } else if (e.contains("resume")) {
                        task.paused = false;
                    }
                    int progress = o.optInt("progress", -1);
                    if (progress >= 0 && !task.points.isEmpty()) {
                        int done = (int) Math.round(task.points.size() * progress / 100.0);
                        for (int i = 0; i < task.points.size(); i++) {
                            task.points.get(i).done = i < done;
                        }
                    }
                }
                appendExecLog("事件 " + event + (message.isEmpty() ? "" : " · " + message));
                refreshFilters();
                refreshTasks();
            } catch (Exception ignored) {
                appendExecLog("任务事件：" + json);
            }
        });
    }

    /** robot_app_service /robot_app/task_event 事件：刷新任务列表与执行详情弹窗状态 */
    @Override
    public void onTaskEvent(String taskId, String event, int progress, String message) {
        runOnUiThread(() -> {
            if (destroyFlag || event == null || event.isEmpty()) return;
            // 建图任务事件（taskId 前缀 map_）：更新地图管理弹窗状态，不进入巡航任务处理
            if (taskId != null && taskId.startsWith("map_")) {
                syncMapBuildStatus(event, message);
                appendExecLog("建图事件 " + event
                        + (message == null || message.isEmpty() ? "" : " · " + message));
                return;
            }
            String e = event.toUpperCase(Locale.US);
            if ("TASKS_CHANGED".equals(e) || taskId == null || taskId.trim().isEmpty()) {
                // 平台任务下发/同步后后端通知：静默重拉机载任务列表（保留筛选与选中项）
                appendExecLog("任务列表更新 " + event
                        + (message == null || message.isEmpty() ? "" : " · " + message));
                loadTasksFromDevice(true);
                return;
            }
            TaskItem task = store.findTask(taskId);
            if (task == null) {
                // 平台任务首次下发时 App 列表可能还没加载到，先拉取列表再把本次事件状态补上
                pendingTaskEventId = taskId;
                pendingTaskEventName = event;
                pendingTaskEventProgress = progress;
                pendingTaskEventMsg = message;
                loadTasksFromDevice(true);
                return;
            }
            applyTaskEvent(task, event, progress, message);
        });
    }

    /** 应用单个任务事件到任务列表/详情（平台任务与本地任务共用） */
    private void applyTaskEvent(TaskItem task, String event, int progress, String message) {
        if (task == null) return;
        String e = event.toUpperCase(Locale.US);
        if ("COMPLETED".equals(e) || "RTL_DONE".equals(e) || "LANDED".equals(e)) {
            task.status = "已完成";
            task.paused = false;
            // 任务结束时机载已归档点云到 <md5>/pcd，强制刷新采集数据
            loadCloudsFromDevice(true);
            clearEgoRouteOnViews();
            syncWaypointsToCloud();
            leaveAutoAfterTask();
        } else if ("CANCELED".equals(e)) {
            // 用户主动停止（App/平台）不是故障，回落到可再次执行的待执行状态
            task.status = "待执行";
            task.paused = false;
            clearEgoRouteOnViews();
            syncWaypointsToCloud();
            leaveAutoAfterTask();
        } else if ("ABORTED".equals(e) || "REJECTED".equals(e)) {
            task.status = "异常";
            task.paused = false;
            clearEgoRouteOnViews();
            syncWaypointsToCloud();
            leaveAutoAfterTask();
        } else if ("GOAL_UNREACHABLE".equals(e)) {
            // 航点级非终态：编排层可能仍在重试/跳过该航点，不能把执行中的任务误判为异常，
            // 保持执行中以便任务页/执行详情始终提供「终止」按钮
            task.status = "执行中";
            task.paused = false;
            showTaskWaypointsOnCloud(task);
        } else if ("STARTED".equals(e) || "ACCEPTED".equals(e)
                || "IN_PROGRESS".equals(e) || "RESUMED".equals(e)) {
            task.status = "执行中";
            task.paused = false;
            showTaskWaypointsOnCloud(task);
        } else if ("HOVER_PAUSED".equals(e) || "HOVERING".equals(e)) {
            task.paused = true;
        }
        if (progress > 0 && !task.points.isEmpty()) {
            int done = (int) Math.round(task.points.size() * progress / 100.0);
            for (int i = 0; i < task.points.size(); i++) {
                task.points.get(i).done = i < done;
            }
        }
        // 导航启动阶段状态：仅由 comms/后端任务事件驱动（消息含“启动”），
        // 记录在 Activity 字段上，打开/重开执行详情也能持续显示启动进度。
        boolean stillRunning = "执行中".equals(task.status);
        boolean starting = stillRunning && !task.paused
                && message != null && message.contains("启动");
        execStarting = starting;
        execStartingMsg = starting ? message : "";
        // 执行详情弹窗同步刷新（进度/状态/操作按钮）
        if (execTask == task) {
            execPaused = task.paused;
            btnExecPause.setText(execPaused ? "继续" : "暂停");
            btnExecPause.setVisibility(stillRunning && !task.buildMap ? View.VISIBLE : View.GONE);
            btnExecStop.setVisibility(stillRunning ? View.VISIBLE : View.GONE);
            execHint.setText(!stillRunning ? task.status
                    : (execPaused ? "已暂停悬停"
                    : (starting ? message : "执行中 " + progress + "%")));
            execProgress.setText(Math.max(progress, 0) + "%");
            if (execStartProgress != null) {
                execStartProgress.setVisibility(starting ? View.VISIBLE : View.GONE);
            }
        }
        // 启动心跳每秒一条，避免日志刷屏（仅首次进入启动阶段记录一条）
        boolean skipStartupLog = starting && message != null && message.contains("正在启动导航服务")
                && !execLog.isEmpty()
                && execLog.get(execLog.size() - 1).contains("正在启动导航服务");
        if (!skipStartupLog) {
            appendExecLog("任务事件 " + event
                    + (message == null || message.isEmpty() ? "" : " · " + message));
        }
        if (task.platform && ("STARTED".equals(e) || "COMPLETED".equals(e)
                || "ABORTED".equals(e) || "CANCELED".equals(e))) {
            String tip = "平台任务";
            if ("STARTED".equals(e)) tip += "开始执行：" + task.name;
            else if ("COMPLETED".equals(e)) tip += "已完成：" + task.name;
            else tip += "已中断：" + task.name;
            toast(tip);
        }
        refreshFilters();
        refreshTasks();
    }

    @Override
    public void onConnectionChanged(boolean isOnline, String reason) {
        runOnUiThread(() -> {
            online = isOnline;
            if (isOnline) {
                loadPresetPoints();
                // 断线重连后同步一次机载任务列表与平台任务最新状态
                loadTasksFromDevice(true);
                syncAvoidConfigFromDevice();
                // 同步机载当前默认地图与首页本地缓存
                loadMapList();
                chipOnline.setText(R.string.online);
                chipOnline.setBackgroundResource(R.drawable.bg_chip_ok);
                chipOnline.setTextColor(0xFF6CE9A6);
            } else {
                chipOnline.setText(R.string.offline);
                chipOnline.setBackgroundResource(R.drawable.bg_chip_bad);
                chipOnline.setTextColor(0xFFFFB4AB);
            }
            if (reason != null && !reason.isEmpty() && !"MOCK".equals(reason)) {
                toast("ROS2 链路：" + reason);
            }
        });
    }

    /* ---------------- 提示 ---------------- */

    private void toast(String message) {
        if (destroyFlag) return;
        toastView.setText(message);
        toastView.setVisibility(View.VISIBLE);
        toastView.setAlpha(0f);
        toastView.animate().alpha(1f).setDuration(150).start();
        ui.removeCallbacks(hideToast);
        ui.postDelayed(hideToast, 2400);
    }

    /* ---------------- 生命周期 ---------------- */

    @Override
    protected void onResume() {
        super.onResume();
        if (rtsp != null) rtsp.resume();
        if (execRtsp != null && execTask != null
                && execOverlay.getVisibility() == View.VISIBLE
                && execLiveContainer.getVisibility() == View.VISIBLE) {
            execRtsp.resume();
        }
    }

    @Override
    protected void onPause() {
        super.onPause();
        if (rtsp != null) rtsp.pause();
        if (execRtsp != null) execRtsp.pause();
    }

    @Override
    protected void onDestroy() {
        destroyFlag = true;
        ui.removeCallbacksAndMessages(null);
        stopLocAlarmSound();
        if (locTone != null) {
            try {
                locTone.release();
            } catch (Exception ignored) {
            }
            locTone = null;
        }
        execGridTimerOn = false;
        if (rtsp != null) rtsp.stop();
        if (execRtsp != null) execRtsp.stop();
        if (ros2 != null) ros2.stop();
        if (wifiLock != null && wifiLock.isHeld()) wifiLock.release();
        super.onDestroy();
    }

    /* ---------------- SuperLIO 漂移全页面警示 ---------------- */
    /** 在 Activity 内容根基上叠加红色告警条，覆盖所有页面与全屏覆盖层 */
    private void setupLocDriftAlert() {
        ViewGroup root = findViewById(android.R.id.content);
        if (root == null) return;
        locAlertBanner = new LinearLayout(this);
        locAlertBanner.setOrientation(LinearLayout.HORIZONTAL);
        locAlertBanner.setGravity(Gravity.CENTER_VERTICAL);
        locAlertBanner.setBackgroundColor(0xFFD92D20);
        locAlertBanner.setPadding(dp(12), dp(7), dp(12), dp(7));
        locAlertBanner.setClickable(false);
        locAlertBanner.setFocusable(false);
        LinearLayout textCol = new LinearLayout(this);
        textCol.setOrientation(LinearLayout.VERTICAL);
        textCol.setGravity(Gravity.CENTER);
        TextView tv = new TextView(this);
        tv.setText("⚠ SuperLIO 定位漂移！请谨慎操作");
        tv.setTextColor(0xFFFFFFFF);
        tv.setTextSize(TypedValue.COMPLEX_UNIT_SP, 18);
        tv.setGravity(Gravity.CENTER);
        textCol.addView(tv);
        locAlertReason = new TextView(this);
        locAlertReason.setTextColor(0xFFFFE4E4);
        locAlertReason.setTextSize(TypedValue.COMPLEX_UNIT_SP, 12);
        locAlertReason.setGravity(Gravity.CENTER);
        textCol.addView(locAlertReason);
        locAlertBanner.addView(textCol, new LinearLayout.LayoutParams(
                0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f));
        TextView close = new TextView(this);
        close.setText("关闭");
        close.setTextColor(0xFFFFFFFF);
        close.setTextSize(TypedValue.COMPLEX_UNIT_SP, 16);
        close.setPadding(dp(12), dp(9), dp(12), dp(9));
        close.setMinHeight(dp(36));
        close.setGravity(Gravity.CENTER);
        close.setOnClickListener(v -> {
            if (locAlertBanner != null) locAlertBanner.setVisibility(View.GONE);
            locDriftDismissed = true;
            stopLocAlarmSound();
        });
        locAlertBanner.addView(close);
        locAlertBanner.setVisibility(View.GONE);
        FrameLayout.LayoutParams lp = new FrameLayout.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT);
        lp.gravity = Gravity.TOP;
        root.addView(locAlertBanner, lp);
    }

    /** comms /mission_event 的 EV_DRIFT / EV_DRIFT_CLEARED：触发全页面警示+发声数秒；恢复（含 GPS 恢复定位）取消标记 */
    private void handleEvDrift(boolean drift, String reason) {
        if (drift) {
            if (!locDriftActive) {
                locDriftActive = true;
                locDriftDismissed = false;
                if (locAlertBanner != null) {
                    locAlertBanner.setVisibility(View.VISIBLE);
                    locAlertBanner.bringToFront();
                }
                startLocAlarmSound();
            } else if (!locDriftDismissed && locAlertBanner != null
                    && locAlertBanner.getVisibility() != View.VISIBLE) {
                locAlertBanner.setVisibility(View.VISIBLE);
                locAlertBanner.bringToFront();
            }
            if (locAlertReason != null) {
                locAlertReason.setText(reason == null ? "" : reason);
                locAlertReason.setVisibility((reason == null || reason.isEmpty()) ? View.GONE : View.VISIBLE);
            }
        } else {
            locDriftActive = false;
            locDriftDismissed = false;
            if (locAlertBanner != null) locAlertBanner.setVisibility(View.GONE);
            stopLocAlarmSound();
        }
    }

    /** 漂移告警声：STREAM_ALARM 蜂鸣约 4 秒，不依赖音频资源文件 */
    private void startLocAlarmSound() {
        stopLocAlarmSound();
        try {
            if (locTone == null) {
                locTone = new ToneGenerator(AudioManager.STREAM_ALARM, ToneGenerator.MAX_VOLUME);
            }
        } catch (Exception e) {
            locTone = null;
        }
        if (locTone == null) return;
        locAlarmUntilMs = SystemClock.uptimeMillis() + 4000;
        locAlarmRunnable = new Runnable() {
            @Override
            public void run() {
                if (destroyFlag || !locDriftActive) return;
                try {
                    locTone.startTone(ToneGenerator.TONE_CDMA_ALERT_CALL_GUARD, 400);
                } catch (Exception ignored) {
                }
                if (SystemClock.uptimeMillis() < locAlarmUntilMs) {
                    ui.postDelayed(this, 600);
                }
            }
        };
        ui.post(locAlarmRunnable);
    }

    private void stopLocAlarmSound() {
        if (locAlarmRunnable != null) {
            ui.removeCallbacks(locAlarmRunnable);
            locAlarmRunnable = null;
        }
        if (locTone != null) {
            try {
                locTone.stopTone();
            } catch (Exception ignored) {
            }
        }
    }
}