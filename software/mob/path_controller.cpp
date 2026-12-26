#include "path_controller.h"
#include "params.h"
#include <math.h>

namespace {
constexpr float PI_F = 3.14159265359f;

float normalize_angle(float a) {
    while (a > PI_F) a -= 2.0f * PI_F;
    while (a < -PI_F) a += 2.0f * PI_F;
    return a;
}
}  // namespace

PathController::PathController(Motor& motor, Sensors& sensors)
    : motor_(motor), sensors_(sensors) {}

void PathController::start(const Segment* segments, size_t count) {
    // start()時点でセグメントを内部バッファへコピー(スナップショット)する。
    // 呼び出し側(mob.ino)は走行コマンドをCore1で直接g_pattern_segmentsへ
    // 積むため、走行中にそのバッファが書き換わっても現在の走行に影響
    // しないよう、ここで独立した控えを持つ(2026-08-02)。
    if (count > MAX_SEGMENTS) count = MAX_SEGMENTS;
    for (size_t i = 0; i < count; i++) {
        segments_storage_[i] = segments[i];
    }
    segments_ = segments_storage_;
    seg_count_ = count;
    seg_index_ = 0;

    start_heading_rad_ = sensors_.get_angle();
    prev_sensors_dist_mm_ = sensors_.get_distance();

    robot_x_mm_ = 0.0f;
    robot_y_mm_ = 0.0f;
    robot_theta_rad_ = 0.0f;

    // 仮想ターゲットの初期位置: ロボット前方 path_follow_mm(既定30mm)。
    target_x_mm_ = params.path_follow_mm;
    target_y_mm_ = 0.0f;
    target_heading_rad_ = 0.0f;
    target_speed_mmps_ = 0.0f;

    omega_ff_radps_ = 0.0f;
    dist_to_target_mm_ = params.path_follow_mm;
    heading_error_rad_ = 0.0f;

    // 衝突検出状態の初期化(PRUNのたびにリセット)
    aborted_ = false;
    collide_front_ticks_ = 0;
    collision_detected_ = false;
    collide_ticks_ = 0;
    wall_fusion_.reset();
    wall_edge_.reset();
    straight_.valid = false;
    edge_side_ = 0;
    edge_prev_dist_mm_ = prev_sensors_dist_mm_;

    if (seg_count_ > 0) {
        begin_segment(0);
    }
}

void PathController::stop() {
    motor_.set_right(0);
    motor_.set_left(0);
    seg_index_ = seg_count_;  // 残りセグメントは破棄する(再開はstart()から)
    target_speed_mmps_ = 0.0f;
    omega_ff_radps_ = 0.0f;
}

void PathController::begin_segment(size_t index) {
    seg_index_ = index;
    seg_start_x_mm_ = target_x_mm_;
    seg_start_y_mm_ = target_y_mm_;
    seg_start_heading_rad_ = target_heading_rad_;
    seg_progress_ = 0.0f;

    const Segment& seg = segments_[index];
    if (seg.type == SegmentType::STRAIGHT) {
        target_speed_mmps_ = seg.v_start_mmps;
        omega_ff_radps_ = 0.0f;
        straight_.valid = true;
        straight_.index = index;
        straight_.x = seg_start_x_mm_;
        straight_.y = seg_start_y_mm_;
        straight_.heading = seg_start_heading_rad_;
    } else {
        target_speed_mmps_ = seg.v_mmps;
        omega_ff_radps_ = seg.dir * seg.v_mmps / seg.radius_mm;
    }
}

void PathController::advance_straight(const Segment& seg, float dt_s) {
    const float remaining = seg.distance_mm - seg_progress_;

    // 台形速度プロファイル(旧FWD/STOPコマンド・その場旋回プロファイルと
    // 同じ考え方): 残り距離が「現在速度からv_endまで減速(加速)するのに
    // 必要な距離」以下になったらv_endへ向け、それ以外はv_cruiseへ向けて
    // 加減速する。
    const float decel_dist =
        fabsf(target_speed_mmps_ * target_speed_mmps_ - seg.v_end_mmps * seg.v_end_mmps) /
        (2.0f * params.path_accel);
    float v_next = target_speed_mmps_;
    if (remaining <= decel_dist) {
        if (target_speed_mmps_ > seg.v_end_mmps) {
            v_next = target_speed_mmps_ - params.path_accel * dt_s;
            if (v_next < seg.v_end_mmps) v_next = seg.v_end_mmps;
        } else {
            v_next = target_speed_mmps_ + params.path_accel * dt_s;
            if (v_next > seg.v_end_mmps) v_next = seg.v_end_mmps;
        }
    } else if (target_speed_mmps_ < seg.v_cruise_mmps) {
        v_next = target_speed_mmps_ + params.path_accel * dt_s;
        if (v_next > seg.v_cruise_mmps) v_next = seg.v_cruise_mmps;
    } else if (target_speed_mmps_ > seg.v_cruise_mmps) {
        v_next = target_speed_mmps_ - params.path_accel * dt_s;
        if (v_next < seg.v_cruise_mmps) v_next = seg.v_cruise_mmps;
    }
    target_speed_mmps_ = v_next;

    float next_progress = seg_progress_ + target_speed_mmps_ * dt_s;
    if (next_progress > seg.distance_mm) next_progress = seg.distance_mm;
    seg_progress_ = next_progress;

    target_x_mm_ = seg_start_x_mm_ + seg_progress_ * cosf(seg_start_heading_rad_);
    target_y_mm_ = seg_start_y_mm_ + seg_progress_ * sinf(seg_start_heading_rad_);
    target_heading_rad_ = seg_start_heading_rad_;
    omega_ff_radps_ = 0.0f;

    if (seg_progress_ >= seg.distance_mm) {
        target_speed_mmps_ = seg.v_end_mmps;
        if (seg_index_ + 1 < seg_count_) {
            begin_segment(seg_index_ + 1);
        } else {
            seg_index_ = seg_count_;  // 完了
            target_speed_mmps_ = 0.0f;
        }
    }
}

void PathController::advance_slalom(const Segment& seg, float dt_s) {
    const float omega_mag = fabsf(seg.v_mmps) / seg.radius_mm;
    float next_progress = seg_progress_ + omega_mag * dt_s;
    if (next_progress > seg.angle_rad) next_progress = seg.angle_rad;
    seg_progress_ = next_progress;

    // 半径radius_mm・方向dirの円弧に沿う位置。導出: 進行方向(=向き)に
    // 対して常に半径方向内側に中心があるという拘束から、
    //   x(phi) = x0 + dir*R*(sin(theta0+dir*phi) - sin(theta0))
    //   y(phi) = y0 + dir*R*(cos(theta0) - cos(theta0+dir*phi))
    // (theta0=セグメント開始時の向き、phi=掃引角度[rad]、R=radius_mm)。
    const float theta = seg_start_heading_rad_ + seg.dir * seg_progress_;
    target_x_mm_ = seg_start_x_mm_ +
        seg.dir * seg.radius_mm * (sinf(theta) - sinf(seg_start_heading_rad_));
    target_y_mm_ = seg_start_y_mm_ +
        seg.dir * seg.radius_mm * (cosf(seg_start_heading_rad_) - cosf(theta));
    target_heading_rad_ = theta;
    target_speed_mmps_ = seg.v_mmps;
    omega_ff_radps_ = seg.dir * seg.v_mmps / seg.radius_mm;

    if (seg_progress_ >= seg.angle_rad) {
        if (seg_index_ + 1 < seg_count_) {
            begin_segment(seg_index_ + 1);
        } else {
            seg_index_ = seg_count_;
            target_speed_mmps_ = 0.0f;
            omega_ff_radps_ = 0.0f;
        }
    }
}

void PathController::advance_target(float dt_s) {
    if (seg_index_ >= seg_count_) {
        // 全セグメント完了: ターゲットはその場に留まる(速度ゼロ)。
        target_speed_mmps_ = 0.0f;
        omega_ff_radps_ = 0.0f;
        return;
    }

    // 追従ゲート(2026-08-02追加): ロボットがターゲットから離れすぎたら、
    // 追いつくまでターゲットの前進を凍結する。上のベアリングブレンドで
    // ロボットがターゲット位置へ向き直る復元力が働くので、待っている間に
    // distが縮まりゲートが解除される。dist_to_target_mm_は前tickのupdate()で
    // 計算済みの値(1tick=1msの遅れは無視できる)。
    if (dist_to_target_mm_ > params.path_gate_mm) {
        target_speed_mmps_ = 0.0f;
        omega_ff_radps_ = 0.0f;
        return;
    }

    const Segment& seg = segments_[seg_index_];
    if (seg.type == SegmentType::STRAIGHT) {
        advance_straight(seg, dt_s);
    } else {
        advance_slalom(seg, dt_s);
    }
}

void PathController::update_odometry() {
    const float theta = sensors_.get_angle() - start_heading_rad_;
    const float dist_now = sensors_.get_distance();
    float delta_mm = dist_now - prev_sensors_dist_mm_;
    if (seg_index_ < seg_count_ &&
        segments_[seg_index_].type == SegmentType::SLALOM) {
        delta_mm *= params.odo_sl_scale;
    }
    prev_sensors_dist_mm_ = dist_now;

    robot_x_mm_ += delta_mm * cosf(theta);
    robot_y_mm_ += delta_mm * sinf(theta);
    robot_theta_rad_ = theta;
}

void PathController::fuse_side_walls(float dt_s) {
    // 迷路の通路に沿う直進(開始時の向きから90°単位)だけで使う。斜め直進は除く。
    if (seg_index_ >= seg_count_ ||
        segments_[seg_index_].type != SegmentType::STRAIGHT ||
        fabsf(sinf(2.0f * seg_start_heading_rad_)) > 0.05f) {
        wall_fusion_.reset();
        return;
    }
    const float nx = -sinf(seg_start_heading_rad_);  // 中心線の左向き法線
    const float ny = cosf(seg_start_heading_rad_);
    odo_lat_mm_ = nx * (robot_x_mm_ - seg_start_x_mm_) + ny * (robot_y_mm_ - seg_start_y_mm_);
    const float yaw = normalize_angle(robot_theta_rad_ - seg_start_heading_rad_);
    const WallFusionConfig cfg = {
        params.wf_ls0, params.wf_rs0, params.wf_ls_mm, params.wf_rs_mm,
        params.wf_ls_rad, params.wf_rs_rad, params.path_wall_present,
        params.wf_disagree, params.wf_tau};
    const float step = wall_fusion_.update(
        cfg, static_cast<float>(sensors_.get_ls()), static_cast<float>(sensors_.get_rs()),
        static_cast<float>(sensors_.get_lf()), yaw, odo_lat_mm_, dt_s);
    robot_x_mm_ += nx * step;
    robot_y_mm_ += ny * step;
}

// 進行方向の推定位置を shift_mm 動かす。仮想ターゲットも経路に沿って同じだけ動かすので、
// 機体との間隔は変わらず、経路(次に曲がる場所)は迷路に対して固定されたまま残る。
void PathController::shift_along(float shift_mm) {
    const float hx = cosf(straight_.heading), hy = sinf(straight_.heading);
    robot_x_mm_ += shift_mm * hx;
    robot_y_mm_ += shift_mm * hy;

    const Segment& seg = segments_[seg_index_];
    if (seg_index_ == straight_.index) {
        // 終端を超えたぶんは次の advance_straight() が終端へ丸め、次の区間へ進む
        seg_progress_ += shift_mm;
        target_x_mm_ += shift_mm * hx;
        target_y_mm_ += shift_mm * hy;
        return;
    }
    // カーブに入った直後: 進み過ぎていたなら直進区間へ巻き戻す
    const float arc_mm = seg_progress_ * seg.radius_mm + shift_mm;
    if (arc_mm >= 0.0f) {
        seg_progress_ = arc_mm / seg.radius_mm;  // 目標位置は次の advance_slalom() で更新
        return;
    }
    seg_index_ = straight_.index;
    seg_start_x_mm_ = straight_.x;
    seg_start_y_mm_ = straight_.y;
    seg_start_heading_rad_ = straight_.heading;
    seg_progress_ = segments_[seg_index_].distance_mm + arc_mm;
    target_x_mm_ = seg_start_x_mm_ + seg_progress_ * hx;
    target_y_mm_ = seg_start_y_mm_ + seg_progress_ * hy;
    target_heading_rad_ = seg_start_heading_rad_;
    omega_ff_radps_ = 0.0f;
}

void PathController::correct_by_wall_edge() {
    const float dist = sensors_.get_distance();
    const float moved = dist - edge_prev_dist_mm_;
    edge_prev_dist_mm_ = dist;
    if (params.we_lead_mm <= 0.0f || !straight_.valid) return;

    // 直進中か、直進に続くカーブに入った直後だけ(向きの条件は WallEdge が見る)。
    const bool usable = seg_index_ < seg_count_ &&
        (seg_index_ == straight_.index || seg_index_ == straight_.index + 1) &&
        fabsf(sinf(2.0f * straight_.heading)) < 0.05f;
    const float hx = cosf(straight_.heading), hy = sinf(straight_.heading);
    const float along = robot_x_mm_ * hx + robot_y_mm_ * hy;
    const float lat = -hy * (robot_x_mm_ - straight_.x) + hx * (robot_y_mm_ - straight_.y);
    // 原点はスタートのマス中心なので、境界は中心から半マスの位置にある
    const float shift = wall_edge_.update(
        static_cast<float>(sensors_.get_ls()), static_cast<float>(sensors_.get_rs()),
        static_cast<float>(sensors_.get_lf()),
        normalize_angle(robot_theta_rad_ - straight_.heading), lat, along,
        0.5f * WallEdge::CELL_MM, moved, usable, params.we_lead_mm);
    if (wall_edge_.side() == 0) return;
    shift_along(shift);
    edge_side_ = wall_edge_.side();
    edge_shift_mm_ = shift;
}

void PathController::update(float dt_s) {
    // 衝突検出後(aborted_)はモーター出力を一切行わない(stop()で停止済みだが、
    // motion_state が PATH_FOLLOW のままの間は update() が呼ばれ続けるため、
    // 誤って再駆動しないようガードする)。
    if (aborted_) {
        motor_.set_right(0);
        motor_.set_left(0);
        return;
    }

    advance_target(dt_s);
    update_odometry();
    fuse_side_walls(dt_s);
    correct_by_wall_edge();

    // 追従(pure pursuit): 仮想ターゲットへのベアリング角と、その方向への
    // 角度誤差(旋回側)、距離誤差(前進側、path_follow_mmを保つ)を計算。
    const float dx = target_x_mm_ - robot_x_mm_;
    const float dy = target_y_mm_ - robot_y_mm_;
    dist_to_target_mm_ = sqrtf(dx * dx + dy * dy);
    // 角度誤差: 追従できているとき(distがpath_follow_mm付近)は「ロボットの
    // 向きとターゲット自身の向き(target_heading、進行方向)の差」を使い高精度に
    // (ベアリング角は追従距離が旋回半径に対して無視できない比率だと幾何学的に
    // ズレるため)。ただしこれだけでは位置の横ずれを戻す復元力が無く、機体の
    // 向きが進行方向から90°を超えて回る(180°/Uターン)と発散する。
    //
    // 位置復元力は2方式ある:
    //  (1) ベアリングブレンド(2026-08-02追加、既定だった方式): distが開くほど、
    //      ロボット→ターゲット位置への「ベアリング角」の差(=位置復元力)へ
    //      滑らかにブレンドする。
    //  (2) Kanayama式横復元力(2026-08-07追加、Phase 2、path_ky>0で有効):
    //      機体フレームでのターゲットの横ずれ e_y に比例する heading バイアスを
    //      毎tick常時重畳する。ベアリングブレンドが「distが開いてから」働く
    //      遅めの機構なのに対し、e_y は即時計算できるためスラローム中や直進中の
    //      横driftを連続的に復元する(ExiaIgnis の Kanayama 制御に相当)。
    //      180°Uターン等で横ずれが大きくても path_ky_max でクランプされ、追従
    //      ゲート(path_gate_mm)がターゲットを止めて復帰を待つのはそのまま機能する。
    // スラローム中の曲率先読み補正(2026-08-08): 仮想ターゲットは path_follow_mm
    // (30mm)先にあるため、カーブではターゲットの接線は自車位置の接線より L/R だけ
    // 曲がりすぎる = 内側をショートカットする角カットの原因(実測: 45°Rスラロームで
    // 弧の内側へ10〜19mm螺旋状に寄り、斜め進入の壁角(180,360)へ衝突した)。
    // スラローム時のみ自車位置の接線を目標方位にするよう L/R を打ち消す
    // (直線は L/R→0 でこの補正は効かない)。
    float heading_err = normalize_angle(target_heading_rad_ - robot_theta_rad_);
    if (seg_index_ < seg_count_ &&
        segments_[seg_index_].type == SegmentType::SLALOM) {
        const Segment& seg = segments_[seg_index_];
        heading_err = normalize_angle(heading_err
                                      - seg.dir * (params.path_follow_mm / seg.radius_mm));
    }
    // Kanayama横復元(lat_bias)は直進セグメントのみ適用する。
    //  (1) スラローム中は30mm先の仮想ターゲットが曲率のため機体フレームで横へ見え、
    //      e_yが純粋な横誤差でなくなり、かつその符号が旋回方向と逆(lat_biasが旋回を
    //      妨害)になる。実測(2026-08-08): 45°Rスラローム中 e_y=+1.5〜18mm→
    //      lat_bias=+0.3〜7.7°(ky=0.004/0.008)が右旋回を妨げ、スラローム出口の機首角
    //      誤差+2.6〜3.6°(北寄り)の原因。
    //  (2) 直進でも機体フレームのe_y(=先読みターゲットの横位置)は機首の方位ずれの
    //      見かけ成分(follow_mm*sin(heading_err))を含むため、スラローム直後に機首が
    //      北寄りのままだと ky 復元が方位補正を打ち消して北ドリフトが増える
    //      (実測: ky=0.004→14.8mm, 0.008→19.8mm)。
    //  そこで横復元は「直進セグメント中心線からの真のクロストラック」を使い、
    //  横位置の復元と方位補正を分離する。壁追従(wall_bias)も直進限定なので整合する。
    const bool on_straight = (seg_index_ < seg_count_) &&
                             (segments_[seg_index_].type == SegmentType::STRAIGHT);
    if (params.path_ky > 0.0f && on_straight) {
        const float pdx = cosf(seg_start_heading_rad_);
        const float pdy = sinf(seg_start_heading_rad_);
        const float lat_err = -pdy * (robot_x_mm_ - seg_start_x_mm_)
                              + pdx * (robot_y_mm_ - seg_start_y_mm_);
        float lat_bias = params.path_ky * (-lat_err);
        if (lat_bias > params.path_ky_max) lat_bias = params.path_ky_max;
        if (lat_bias < -params.path_ky_max) lat_bias = -params.path_ky_max;
        heading_error_rad_ = normalize_angle(heading_err + lat_bias);
    } else if (dist_to_target_mm_ > 1.0f && params.path_blend_mm > 0.1f) {
        const float bearing_err = normalize_angle(atan2f(dy, dx) - robot_theta_rad_);
        float blend = (dist_to_target_mm_ - params.path_follow_mm) / params.path_blend_mm;
        if (blend < 0.0f) blend = 0.0f;
        if (blend > 1.0f) blend = 1.0f;
        // heading_err基準にbearing_errへの差分をblendで混ぜる(角度差を
        // normalizeしてから補間することで±πの巻きに強くする)。
        const float delta = normalize_angle(bearing_err - heading_err);
        heading_error_rad_ = normalize_angle(heading_err + blend * delta);
    } else {
        heading_error_rad_ = heading_err;
    }

    // 側壁による横位置補正(壁追従)。直進セグメントで両側に壁があるときだけ、
    // ls/rs差から機体を迷路中心へ寄せる微小な heading バイアスを重畳する。
    // gyro heading制御自身がこのバイアスへ追従して中心へ寄り、寄れば(rs-ls)→0で
    // バイアスも消える。robot相対(左右センサ)なので全方位で成立する。
    // 側壁センサは角度に敏感で near-straight のときだけ信頼できるため、直進中
    // (heading制御でほぼまっすぐ)に限定し、ゲインは小さくバイアスをクランプする。
    // 既定 path_wall_kp=0 で無効(PSETで有効化・ライブ調整する)。
    if (params.wf_tau <= 0.0f && params.path_wall_kp > 0.0f && seg_index_ < seg_count_ &&
        segments_[seg_index_].type == SegmentType::STRAIGHT) {
        const float ls = static_cast<float>(sensors_.get_ls());
        const float rs = static_cast<float>(sensors_.get_rs());
        if (ls > params.path_wall_present && rs > params.path_wall_present) {
            // rs>ls(右/右壁寄り)→ 左(CCW,+heading)へ寄せる = 中心へ。
            float wall_bias = params.path_wall_kp * (rs - ls);
            if (wall_bias > params.path_wall_bias_max) wall_bias = params.path_wall_bias_max;
            if (wall_bias < -params.path_wall_bias_max) wall_bias = -params.path_wall_bias_max;
            heading_error_rad_ = normalize_angle(heading_error_rad_ + wall_bias);
        }
    }

    const float dist_error_mm = dist_to_target_mm_ - params.path_follow_mm;

    // 衝突検出(2026-08-09): 位置誤差(dist)か方位誤差(heading)がしきい値を
    // 超えた状態が path_collide_ms 継続したら「壁に衝突した」とみなして
    // 走行を中断する。壁に押し付けられると target は進み続けるのに機体が
    // 動かないため dist が開く(ストール)、または機体が偏向されて heading
    // が開く。正常な直進/スラロームの過渡(launch 時の dist とスラローム中の
    // heading スパイク)は短時間で収まるため、継続時間条件で誤検知を防ぐ。
    if (params.path_collide_ms > 0.0f) {
        const bool exceed =
            dist_to_target_mm_ > params.path_collide_dist_mm ||
            fabsf(heading_error_rad_) > params.path_collide_ang_rad;
        if (exceed) {
            if (++collide_ticks_ >=
                static_cast<uint32_t>(params.path_collide_ms)) {
                collision_detected_ = true;
                aborted_ = true;
                stop();  // モーター停止・残りセグメント破棄
                return;
            }
        } else {
            collide_ticks_ = 0;
        }
    }

    // 前壁への衝突(2026-12-26): 壁に押し付けられて車輪が空転するとオドメトリは進み続け、
    // 上の位置誤差では検出できない。前センサが正常走行では出ない値(90mmで約890、衝突時
    // 1100〜1700)を続けたら衝突とみなす。壁センサLEDが有効なときだけ値が出る。
    if (params.path_collide_lf > 0.0f) {
        if (static_cast<float>(sensors_.get_lf()) > params.path_collide_lf) {
            if (++collide_front_ticks_ >= COLLIDE_FRONT_TICKS) {
                collision_detected_ = true;
                aborted_ = true;
                stop();
                return;
            }
        } else {
            collide_front_ticks_ = 0;
        }
    }

    float vbatt = sensors_.get_battery_voltage();
    if (vbatt < 6.0f) vbatt = params.vbatt_nom;  // 起動直後・異常値ガード
    const float kf_fwd = params.kf_duty_per_mps * (params.vbatt_nom / vbatt);

    // 前進側: フィードフォワード(ターゲットの目標速度) + 距離誤差のP
    // (離れすぎたら加速、近すぎたら減速)。
    float duty_common = kf_fwd * (target_speed_mmps_ / 1000.0f) + params.path_kp_fwd * dist_error_mm;
    if (duty_common > params.path_out_max) duty_common = params.path_out_max;
    if (duty_common < -params.path_out_max) duty_common = -params.path_out_max;

    // 旋回側: 幾何フィードフォワード(スラローム中の目標角速度) + 方位
    // 誤差のP + 角速度誤差(ジャイロ実測との差)のD的な補正。
    const float rate_error = omega_ff_radps_ - sensors_.get_gyro_z();
    float duty_diff = params.path_kf_ang * omega_ff_radps_
                     + params.path_kp_ang * heading_error_rad_
                     + params.path_kd_ang * rate_error;
    if (duty_diff > params.path_out_max) duty_diff = params.path_out_max;
    if (duty_diff < -params.path_out_max) duty_diff = -params.path_out_max;

    float u_r = duty_common + duty_diff;
    float u_l = duty_common - duty_diff;
    if (u_r > 1023.0f) u_r = 1023.0f;
    if (u_r < -1023.0f) u_r = -1023.0f;
    if (u_l > 1023.0f) u_l = 1023.0f;
    if (u_l < -1023.0f) u_l = -1023.0f;

    motor_.set_right(static_cast<int16_t>(u_r));
    motor_.set_left(static_cast<int16_t>(u_l));
}
