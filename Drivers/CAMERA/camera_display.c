/**
 ****************************************************************************************************
 * @file        camera_display.c
 * @brief       NT99141(RGB565) -> ST7789(SPI) 显示桥接（HAL 版，开源驱动路径）
 *
 * @note        设计要点：
 *          1. DCMI 用 SNAPSHOT 模式把一整帧(320x240 RGB565)捕获到 AXI SRAM 的固定缓冲
 *             (0x2405A800，DMA1 可访问，且不与 ST7789 的 DMA 缓冲重叠)。
 *          2. 捕获完成（HAL_DCMI_FrameEventCallback，本 HAL 版本 SNAPSHOT 的收尾回调）后，
 *             调用 ST7789_StreamStart，由生产者回调把相机 320x240 转置旋转成屏幕 240x320
 *             的像素流，经 SPI2 DMA 推到 LCD。
 *          3. 整帧 SPI 发完（done 回调）后，再启动下一帧 SNAPSHOT 捕获。
 *             由于"先捕获完一帧，再慢慢发给 SPI"，SPI 发送期间不会改写正在用的帧缓冲，
 *             因此无需双缓冲、也不会出现撕裂。
 *          4. 当前工程未开启 D-Cache，缓冲直接一致；若以后开 Cache，见下方 SCB 维护注释。
 *
 * @section    本文件功能分区（便于维护，逻辑已对齐原始实现）：
 *              [1] 头文件包含与常量定义
 *              [2] 相机帧缓冲与可调参数（诊断/色彩/白平衡）
 *              [3] 运行状态与诊断量
 *              [4] 生产者上下文
 *              [5] 生产者回调 cam_producer（转置 + 色彩修复）
 *              [6] 帧完成 / DCMI 帧回调
 *              [7] 生命周期：启动 / 停止
 *              [8] 自愈心跳 camera_display_kick
 *              [9] 查询接口
 ****************************************************************************************************
 */

/* ========================================================================== */
/*  [1] 头文件包含与常量定义                                                   */
/* ========================================================================== */
#include "camera_display.h"
#include "nt99141.h"
#include "st7789.h"
#include "dcmi.h"       /* DCMI_HandleTypeDef hdcmi; */

/* 摄像头输出尺寸 */
#define CAM_W   320U
#define CAM_H   240U
/* 屏幕窗口尺寸 */
#define SCR_W   CAMERA_DISPLAY_WIDTH
#define SCR_H   CAMERA_DISPLAY_HEIGHT

/* 一整帧的 32 位字数（DCMI 8 位模式每次搬运 2 个 RGB565 像素 = 1 个 32 位字） */
#define CAM_FRAME_WORDS   ((CAM_W * CAM_H) / 2U)

/* ========================================================================== */
/*  [2] 相机帧缓冲与可调参数                                                   */
/* ========================================================================== */

/* 相机帧缓冲：固定在 AXI SRAM(0x24000000 起，512KB)的顶部。
 * 0x2405A800 = 0x24080000(末端) - 153600 字节(整帧)，与从底部增长的
 * .bss/heap/stack(.ANY) 互不重叠；DMA1 可访问，且不与 ST7789 的 s_dma_buf 冲突。 */
static uint16_t g_cam_frame[CAM_W * CAM_H] __attribute__((at(0x2405A800)));

/* 开机诊断信标开关：
 *   1 = 开机依次闪 WHITE / YELLOW / CYAN 指示 boot 进度（每步 500ms），用于定位卡在哪一步；
 *   0 = 直接清屏后出图（正常使用）。
 * 失败指示色（RED / MAGENTA / BLUE）不受此开关影响，始终保留。 */
#ifndef CAM_DIAG_BEACON
#define CAM_DIAG_BEACON   0
#endif

/* 采集静默判定阈值：超过这个毫秒数帧计数没有增长，就认为链路死了并重建 */
#define CAM_STALL_MS      500U

/* 相机像素 -> ST7789 输出的色彩/字节修复。
 * 实测结论（无串口、肉眼 A/B 后锁定）：
 *   - g_cam_frame 经 DCMI(8bit) 落盘的 16 位像素是【BGR565，小端存储】；
 *   - ST7789 流式引擎把 dst[] 的字节按内存序直接发 SPI（不做额外字节交换，
 *     只有 ST7789_ProduceImage/DrawImage 普通画图路径才做 __REV16），
 *     且 ST7789 处于 MADCTL_RGB 模式，因此它期望收到【大端 RGB565】
 *     （内存低字节 = R[4:0]|G[5:3]，高字节 = G[2:0]|B[4:0]）。
 *   - 故每像素两步：① 把 BGR 的 R/B 互换成 RGB（G 不变）；② __REV16 转成大端再发。
 *   若改完后仍"红蓝反了"，说明 cam 缓冲其实是 RGB565，把下面 1U 改成 0U 即可。 */
#ifndef CAM_PIXEL_BGR
#define CAM_PIXEL_BGR   1U
#endif

/* 绿通道增益（软件端的兜底补偿）。Q8 定点：256 = 不衰减；<256 压低绿、校正绿偏重。
 * 正常情况应保持 256：因 nt99141_outsize_set(320,240) 已按原厂 RBG565_Mode 写入
 * 工厂调好的 R/B 通道色彩增益(0x32C0=0x84..0xA4)与饱和度(0x32F3=0x80)，传感器端颜色已正确，
 * 不需软件再压绿。若实测仍偏绿，可逐步调小（240→224→208）做软件补偿；调过头变品红则调大。
 * 历史：此前偏绿的根因是 outsize_set 一直用原厂【通用模式】增益 0x5A/0x7A（R、B 偏低），
 * 而 RGB565 直出应【工厂值】0x84/0xA4（R、B 各提约 1.4~1.5 倍、G 不变），故绿相对偏重。
 * 注：0x32C0~0x32CD 是【R/G/B 通道色彩增益】表（RGB565 直出用 0x84..0xA4，通用用 0x5A..0x7A），
 *     并非 AE/AGC；真正的 CCM 色彩矩阵在 0x3302~0x3313（已由 init_reg_tbl 加载）。 */
#ifndef CAM_GREEN_GAIN
#define CAM_GREEN_GAIN   256U
#endif

/* ===== YUV422 软件转 RGB565（治本方案，与例程 camera_yuv.c 一致）=====
 * 根因：RGB565 直出会【绕过】传感器 ISP 在 YUV 域做的 AWB/CCM 色彩处理，
 *       所以无论怎么调字节序、BGR/RGB、绿增益、0x32C0 增益都发绿。
 * 正解（例程已验证颜色正常）：让传感器输出 YUV422(0x32F0=0x01)，由 MCU 用
 *       标准 BT.601 系数转 RGB565 —— 色彩由传感器 ISP 负责，转换是标准数学。
 * 饱和度：100 = 标准转换；例程默认 150（原作者为修正显示颜色特意调高，见
 *       例程 camera_yuv.c 的 sat_index=4 / sat_levels[4]=150）。
 *       颜色过浓改小、过淡改大即可，无需动其它地方。 */
#ifndef CAM_YUV_SATURATION
#define CAM_YUV_SATURATION   150U
#endif

#define CAM_YUV_CLIP(x)   (((x) < 0) ? 0 : (((x) > 255) ? 255 : (x)))

/* BT.601 色度系数与饱和度合成【编译期 Q16 常数】：
 *   c = k * sat / 100 / 256   →   Q16 表示为  k * sat * 256 / 100
 * 于是运行时每个色度分量只需 1 次乘法 + 1 次 >>16，完全不需要查表。
 *
 * 为什么不用查表：本工程 D-Cache 是关闭的，查表意味着每次都走慢速 AXI SRAM。
 * 生产者时间预算只有约 128 周期/像素（推导见 cam_producer 处），查表版每像素
 * 5 次无缓存取数几乎吃光预算，填充跟不上 SPI DMA，块边界会发出未填完的数据
 * → 屏幕呈现"分块撕裂"。改成乘加后每像素只剩 1 次内存访问。 */
#define CAM_YUV_C(k)     ((int32_t)(((int32_t)(k) * (int32_t)CAM_YUV_SATURATION * 256) / 100))
#define CAM_YUV_C_RV     CAM_YUV_C(409)     /* Cr -> R */
#define CAM_YUV_C_GU     CAM_YUV_C(-100)    /* Cb -> G */
#define CAM_YUV_C_GV     CAM_YUV_C(-208)    /* Cr -> G */
#define CAM_YUV_C_BU     CAM_YUV_C(516)     /* Cb -> B */

/* 白平衡锁定模式（消除"近景绿、远景红"这类随取景距离漂移的偏色）。
 * 根因：本工程 NT99141 初始化开了 AWB(0x3201 bit4)，AWB 会按【当前画面内容】不停重估
 *       白点——近景绿物体占主导时把白点往绿拉、远景红背景占主导时往红拉，于是颜色随
 *       距离变。锁定后改用手动 R/B 增益(0x3290/0x3296)，白点固定、不再漂移。
 *   = 0  : 保持 AWB 开（默认，不动白平衡，先用于确认 CAM_GREEN_GAIN 是否够）
 *   = 1  : 关 AWB，手动 R/B 增益(B 偏高、偏冷) —— 适合暖光(白炽)环境
 *   = 2/3: 关 AWB，R 增益偏高(偏暖)            —— 适合冷光/当前"整体偏绿"场景，先试这个
 *   = 4  : 关 AWB，B 增益很高(极冷)
 * 注意：锁定后手动增益已提红/蓝压绿，CAM_GREEN_GAIN 可能需要回调(往 256 调大)避免过红。 */
#ifndef CAM_AWB_LOCK_MODE
#define CAM_AWB_LOCK_MODE   0U
#endif

/* ========================================================================== */
/*  [3] 运行状态与诊断量                                                       */
/* ========================================================================== */

/* 运行状态：1 = 采集链路运行中（帧回调 / cam_done 才会真正动作） */
static volatile uint8_t g_running      = 0U;
/* 中断里发现"重启采集失败"时置位，交给主循环的 camera_display_kick() 处理 */
static volatile uint8_t g_need_restart = 0U;

/* ---- 诊断量（供 main 循环读取，把"不可见"变成"看得见"）---- */
/* 注意：本工程无空闲 LED / 无串口，唯一可见输出是 LCD。
 * 设计：首帧回调若在 2 秒内触发，则正常显示实时画面；
 *       若 2 秒内一直没触发，main 循环填蓝屏(证明固件活着 + 故障在相机/DCMI 侧)。 */
volatile uint32_t g_cam_frame_cnt   = 0U;   /* 已抓到的帧数（帧回调每触发一次 +1）*/
volatile uint32_t g_first_frame_ts  = 0U;   /* 首帧到达时的 SysTick 毫秒计数(0=尚未到) */
volatile uint8_t  g_cam_stream_err  = 0U;   /* ST7789_StreamStart / DCMI 重启失败的次数 */
volatile uint32_t g_cam_restart_cnt = 0U;   /* camera_display_kick() 重建采集链路的次数 */

/* 由 SysTick 1ms 中断累加的全局毫秒计数（在 main.c 的 HAL_IncTick 钩子里 +1）。
 * 帧回调里只做简单赋值，不调用 HAL_Delay，避免 ISR 中延时。 */
extern volatile uint32_t g_sys_ms;

/* ========================================================================== */
/*  [4] 生产者上下文                                                           */
/* ========================================================================== */
/* 生产者上下文：记录源帧与已经输出的像素计数。
 * cam_producer 每次被 ST7789 流式引擎调用时传入，保证跨多次分块填充的状态连续。 */
typedef struct {
    const uint16_t *cam;     /* 已捕获完成的相机帧 */
    uint32_t        out_idx; /* 已经交给 ST7789 的屏幕像素数 */
} cam_prod_ctx_t;

static cam_prod_ctx_t g_prod_ctx;

/* ========================================================================== */
/*  [5] 生产者回调 cam_producer（YUV422 转 RGB565 + 90° 转置）                 */
/* ========================================================================== */

/**
 * @brief  ST7789 数据生产者：YUV422 转 RGB565，并把相机 320x240 转置成屏幕 240x320 输出
 *
 * @note   【时序预算·关键】本函数在 SPI DMA 中断里被调用，用来在 DMA 发送另一个
 *         半区的同时回填当前半区。回填 N 个像素的时间，必须小于 DMA 发完另一个半区
 *         N 个像素的时间，否则块还没填完就被发出，屏幕会出现"分块撕裂"。
 *         预算推导：APB1 = SYSCLK/4，SPI2 预分频 2 → SPI ≈ 60MHz；
 *         半区 1200 像素 = 2400 字节 = 19200 bit ÷ 60MHz = 320us；
 *         CPU 480MHz → 320us ≈ 153600 周期 ÷ 1200 像素 ≈ **128 周期/像素**。
 *         且本工程 D-Cache 关闭，每次访问 g_cam_frame(AXI SRAM) 都是慢速访问，
 *         所以这里刻意【不用查表】（查表每像素 5 次无缓存取数会吃光预算），
 *         改用 Q16 常数乘加，使每像素只剩 1 次内存访问。
 *
 * @note   在 SPI DMA 中断上下文执行，必须短小、不能阻塞/调用 SPI。
 *         输出像素按 ST7789 要求的字节序（高字节在前）写入 dst。
 *         转置映射：屏幕像素 (sx, sy) <- 相机像素 (cam_row=sx, cam_col=sy)
 *                   => cam_idx = sx*CAM_W + sy。这相当于把横屏相机旋转 90° 到竖屏。
 * @retval 实际写入的像素数（通常等于 max_px）
 */
static uint16_t cam_producer(uint16_t *dst, uint16_t max_px, uint32_t block_index, void *ctx)
{
    cam_prod_ctx_t *c = (cam_prod_ctx_t *)ctx;
    uint32_t total = (uint32_t)SCR_W * SCR_H;
    uint32_t out   = c->out_idx;
    uint16_t sx, sy, i, rgb, g6;
    uint32_t cam_idx, word;
    uint8_t  cb, cr, yv;
    int32_t  yy, rr, gg, bb, dcb, dcr;

    (void)block_index;
    (void)g6;           /* CAM_GREEN_GAIN==256 时该变量不参与运算，消除未使用告警 */

    /* 只在入口做一次除法把线性输出下标拆成屏幕坐标，循环内全部用增量推进。
     * SCR_W=240 不是 2 的幂，逐像素取模/除法会退化成软件除法；本函数在
     * 中断上下文里一次要产出上千像素，必须避免。 */
    sx      = (uint16_t)(out % SCR_W);            /* 屏幕列 = 相机行号 */
    sy      = (uint16_t)(out / SCR_W);            /* 屏幕行 = 相机列号 */
    cam_idx = (uint32_t)sx * CAM_W + sy;          /* 转置映射 */

    for (i = 0U; i < max_px; i++, out++)
    {
        if (out >= total)
        {
            dst[i] = 0U;     /* 越界保护（正常不会触发） */
            continue;
        }

        /* ---- YUV422 -> RGB565（标准 BT.601，Q16 乘加实现，不查表）----
         * YUV422 每两个水平相邻像素共用一组 Cb/Cr，打包成一个 32 位字；
         * 小端 DMA 写入后的内存字节序：byte0=Y0, byte1=Cb, byte2=Y1, byte3=Cr。
         * 当前像素取字内第 0 个还是第 1 个，由 cam_idx 奇偶决定（CAM_W=320 为偶数，
         * 故 cam_idx>>1 就是字下标、cam_idx&1 就是字内序号，不会错位）。 */
        word = ((const uint32_t *)c->cam)[cam_idx >> 1];
        cb   = (uint8_t)((word >> 8)  & 0xFFU);
        cr   = (uint8_t)((word >> 24) & 0xFFU);
        yv   = (cam_idx & 1U) ? (uint8_t)((word >> 16) & 0xFFU)
                              : (uint8_t)( word        & 0xFFU);

        /* 亮度：YCbCr 的 Y 先减 16 并限幅，再乘 BT.601 的 298 后右移 8 位 */
        yy = (int32_t)yv - 16;
        if (yy < 0) { yy = 0; }
        yy = (298 * yy + 128) >> 8;

        /* 色度：Q16 常数量化后 1 次乘法 + 1 次移位即可（不查表） */
        dcb = (int32_t)cb - 128;
        dcr = (int32_t)cr - 128;

        rr = CAM_YUV_CLIP(yy + ((dcr * CAM_YUV_C_RV) >> 16));
        gg = CAM_YUV_CLIP(yy + ((dcb * CAM_YUV_C_GU) >> 16) + ((dcr * CAM_YUV_C_GV) >> 16));
        bb = CAM_YUV_CLIP(yy + ((dcb * CAM_YUV_C_BU) >> 16));

        rgb = (uint16_t)(((uint16_t)(rr & 0xF8) << 8) |
                         ((uint16_t)(gg & 0xFC) << 3) |
                         ((uint16_t)bb >> 3));

#if (CAM_GREEN_GAIN != 256U)
        /* 可选：转换后再压一点绿。YUV 路径下颜色本已正常，一般保持 256 不动；
         * 仅当实测仍偏绿时才调小（240/224/208）。Q8 定点，只动中间 6 位 G。 */
        g6 = (rgb >> 5) & 0x3FU;
        g6 = (uint16_t)((g6 * CAM_GREEN_GAIN) >> 8);
        if (g6 > 0x3FU) { g6 = 0x3FU; }
        rgb = (uint16_t)((rgb & 0xF81FU) | (g6 << 5));
#endif

        /* ST7789 处于 MADCTL_RGB、SPI 高字节先发，故转成大端再送 */
        dst[i] = (uint16_t)__REV16(rgb);

        /* 沿屏幕行方向前进一格 => 相机列号不变、相机行号 +1 => cam_idx += CAM_W */
        sx++;
        cam_idx += CAM_W;
        if (sx >= SCR_W)
        {
            sx      = 0U;
            sy++;
            cam_idx = sy;    /* 换行: 回到相机第 0 行的下一列 */
        }
    }

    c->out_idx += max_px;
    return max_px;
}

/* ========================================================================== */
/*  [6] 帧完成 / DCMI 帧回调                                                   */
/* ========================================================================== */

/**
 * @brief  整帧 SPI 发送完成回调：启动下一帧 SNAPSHOT 捕获
 * @note   在 SPI EOT 中断上下文执行。
 */
static void cam_done(void *ctx)
{
    (void)ctx;
    if (g_running == 0U)
    {
        return;
    }

    if (HAL_DCMI_Start_DMA(&hdcmi, DCMI_MODE_SNAPSHOT,
                           (uint32_t)g_cam_frame, CAM_FRAME_WORDS) != HAL_OK)
    {
        /* 重启采集失败（DCMI/DMA 状态异常）。当前在 SPI 中断上下文，不做重量级恢复，
         * 只置标志，由主循环的 camera_display_kick() 重建链路。 */
        g_cam_stream_err++;
        g_need_restart = 1U;
    }
}

/**
 * @brief  DCMI 一帧捕获完成回调：把刚抓到的帧推到 ST7789
 * @note   本 HAL 版本在 SNAPSHOT 模式下，DMA 传输完成后会自动使能 FRAME 中断，
 *         帧结束时触发此回调（HAL_DCMI_FrameEventCallback）。此时 ST7789 上一帧
 *         早已发完，SPI 空闲，相机帧已在 g_cam_frame 中。
 */
void HAL_DCMI_FrameEventCallback(DCMI_HandleTypeDef *hdcmi_inst)
{
    (void)hdcmi_inst;
    if (g_running == 0U)
    {
        return;
    }

    /* 诊断：统计帧数，并记录首帧到达时刻（用于 main 的"2 秒无帧=蓝屏"判定） */
    g_cam_frame_cnt++;
    if (g_first_frame_ts == 0U)
    {
        g_first_frame_ts = g_sys_ms;
    }

    /* 若以后开启 D-Cache，此处需：SCB_InvalidateDCache_by_Addr(g_cam_frame, sizeof) */

    g_prod_ctx.cam     = g_cam_frame;
    g_prod_ctx.out_idx = 0U;

    if (ST7789_StreamStart(0U, 0U, SCR_W - 1U, SCR_H - 1U,
                           cam_producer, &g_prod_ctx, cam_done) != HAL_OK)
    {
        /* 上一次 ST7789 推流还没结束就被抢占（理论上不会发生，因为本设计是发完才重抓）。
         * 计数并在下一帧再试。 */
        g_cam_stream_err++;
    }
}

/* ========================================================================== */
/*  [7] 生命周期：启动 / 停止                                                  */
/* ========================================================================== */

/**
 * @brief  启动相机显示
 * @note   失败指示色（始终有效，与 CAM_DIAG_BEACON 无关）:
 *          RED    : 传感器初始化失败(I2C 没扫到 0x1410 / 写表失败)
 *          MAGENTA: DCMI DMA 启动失败
 *          BLUE   : 启动后 3 秒内 DCMI 一帧都没抓到(故障在相机/DCMI 同步侧)
 *         把 CAM_DIAG_BEACON 定义为 1 时，另外会依次闪 WHITE/YELLOW/CYAN 指示
 *         boot 进度（进入函数 / 传感器初始化完成 / 输出尺寸设置完成），用于定位卡死点。
 */
int camera_display_start(void)
{
    int ret;

#if CAM_DIAG_BEACON
    ST7789_Fill_Color(WHITE);       /* 已进入 camera_display_start */
    HAL_Delay(500);
#endif

    /* 1. 初始化传感器（含 PWDN/RESET 时序、SCCB 地址扫描、写初始化表） */
    ret = (int)nt99141_init();
    if (ret != 0)
    {
        ST7789_Fill_Color(RED);     /* 红屏：传感器初始化失败 */
        return ret;
    }

#if CAM_DIAG_BEACON
    ST7789_Fill_Color(YELLOW);      /* 传感器初始化成功 */
    HAL_Delay(500);
#endif

    /* 2. 设置输出尺寸 320x240 RGB565（时序/缩放；会先写一组通用色彩增益 0x32C0=0x5A） */
    nt99141_outsize_set(0U, 0U, CAM_W, CAM_H);
#if CAM_DIAG_BEACON
    ST7789_Fill_Color(CYAN);        /* 输出尺寸已设置 */
    HAL_Delay(500);
#endif

    /* 3. 可选：锁定白平衡，消除 AWB 随画面内容漂移导致的"近绿远红"距离相关偏色。
     *    放在 outsize_set 之后，避免被其 0x3201=0x7F 覆盖。
     *    0 = 不锁定(保持 AWB 开)；1~4 = 关 AWB 并套用手动 R/B 增益预设。
     *
     *    ⚠️ 这里【不要】调用 nt99141_rgb565_mode()：它会写 0x32FF(隐藏输出控制)，
     *    而原厂 RBG565_Mode 表在改完 0x32FF/0x32F0 后会用 {0x3021,0x06} 重新起输出；
     *    本工程 nt99141_rgb565_reg_tbl 缺这条收尾，直接调用会让 DVP 停输出 → 无帧 → 蓝屏。
     *    工厂的色彩增益改在 nt99141_outsize_set(320,240) 里按原厂值直接写。 */
#if (CAM_AWB_LOCK_MODE != 0U)
    nt99141_light_mode((uint8_t)CAM_AWB_LOCK_MODE);
#endif

    /* 5. 清屏，避免残留旧画面 */
    ST7789_Fill_Color(BLACK);
    ST7789_StreamWait();   /* 等清屏 SPI 发完, 否则第一帧 ST7789_StreamStart 会因 busy 返回而被丢弃 */

    /* 4. 启动连续采集：每抓一帧就推到屏，发完再抓下一帧 */
    g_running = 1U;
    if (HAL_DCMI_Start_DMA(&hdcmi, DCMI_MODE_SNAPSHOT,
                           (uint32_t)g_cam_frame, CAM_FRAME_WORDS) != HAL_OK)
    {
        g_running = 0U;
        ST7789_Fill_Color(MAGENTA);   /* 品红：DCMI DMA 启动失败 */
        return -1;
    }

    /* 5. 等待首帧（最多 3 秒），不依赖 main 循环看门狗。
     *    若 DCMI 一直没收到有效视频，则填蓝屏并停止采集；
     *    若收到帧，FRAME 回调会自动启动 ST7789 流式推屏，之后由
     *    "帧回调 -> 推屏 -> cam_done -> 重启采集" 自持循环。 */
    uint32_t t0 = HAL_GetTick();
    while (g_cam_frame_cnt == 0U)
    {
        if ((HAL_GetTick() - t0) >= 3000U)
        {
            g_running = 0U;
            HAL_DCMI_Stop(&hdcmi);
            ST7789_StreamWait();
            ST7789_Fill_Color(BLUE);   /* 蓝屏：3 秒无帧 = DCMI 没收到有效视频 */
            return -2;
        }
        HAL_Delay(10);
    }

    return 0;
}

/**
 * @brief  停止相机显示
 * @note   先停 DCMI 采集，再停 ST7789 流式传输。
 */
void camera_display_stop(void)
{
    g_running = 0U;

    /* 先停 DCMI 采集，再停 ST7789 流式传输 */
    HAL_DCMI_Stop(&hdcmi);
    ST7789_StreamWait();
    ST7789_StreamAbort();
}

/* ========================================================================== */
/*  [8] 自愈心跳 camera_display_kick                                          */
/* ========================================================================== */

/**
 * @brief  相机采集自愈心跳：需在 main 循环里周期调用（建议 50~200ms 一次）
 * @note   "帧回调 -> 推屏 -> cam_done -> 重启采集" 是一条自持中断环路，任何一环
 *         出错（DCMI overrun、DMA 传输错误、HAL 状态被置回 READY 但不再产生 FRAME
 *         中断）都会让环路静默停摆，表现为画面卡在最后一帧不动。
 *         本函数监控帧计数，若超过 CAM_STALL_MS 没有增长（或中断里已标记重启失败），
 *         就在主循环（线程上下文）里安全重建整条采集链路。
 */
void camera_display_kick(void)
{
    static uint32_t last_cnt  = 0U;
    static uint32_t last_tick = 0U;
    uint32_t now = HAL_GetTick();
    uint32_t cnt = g_cam_frame_cnt;

    if (g_running == 0U)
    {
        return;      /* 未运行（或已被判定为相机侧故障），不干预 */
    }

    if (last_tick == 0U)
    {
        last_tick = now;
        last_cnt  = cnt;
    }

    /* 帧计数在涨 => 链路健康，刷新观察基准 */
    if (cnt != last_cnt)
    {
        last_cnt  = cnt;
        last_tick = now;
    }

    if ((g_need_restart == 0U) && ((now - last_tick) < CAM_STALL_MS))
    {
        return;      /* 一切正常 */
    }

    /* ---- 链路停摆，重建 ---- */
    g_need_restart = 0U;
    g_cam_restart_cnt++;

    HAL_DCMI_Stop(&hdcmi);
    ST7789_StreamWait();
    ST7789_StreamAbort();

    if (HAL_DCMI_Start_DMA(&hdcmi, DCMI_MODE_SNAPSHOT,
                           (uint32_t)g_cam_frame, CAM_FRAME_WORDS) != HAL_OK)
    {
        g_cam_stream_err++;
    }

    last_tick = HAL_GetTick();
    last_cnt  = g_cam_frame_cnt;
}

/* ========================================================================== */
/*  [9] 查询接口                                                              */
/* ========================================================================== */

/**
 * @brief  查询相机显示是否在运行（供 main 诊断看门狗使用）
 * @retval 1 运行中；0 已停止。
 */
uint8_t camera_display_is_running(void)
{
    return g_running;
}
