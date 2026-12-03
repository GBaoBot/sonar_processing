#include "sonar_processing/core/cfar/os_cfar.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

#include <opencv2/imgproc.hpp>

namespace sonar_processing::core
{

namespace
{
inline int training_cell_count(int guard_x, int guard_y, int outer_x, int outer_y)
{
  return (2 * outer_x + 1) * (2 * outer_y + 1) - (2 * guard_x + 1) * (2 * guard_y + 1);
}

inline double os_pfa(int n, int k, double alpha)
{
  double log_pfa = 0.0;
  for (int i = 0; i < k; i++) {
    log_pfa += std::log(static_cast<double>(n - i)) - std::log(n - i + alpha);
  }
  return std::exp(log_pfa);
}

// Section 3.3.4: incremental k-th order statistic search using the breakdown point.
// Starts from the previous statistic P. Invariant on entry and exit: L = #training values < P.
// Returns the smallest v with count(<= v) >= k. P stays in [0, 255]: walking down needs
// L >= k >= 1 values below P (so P > 0), and walking up stops at 255 at the latest because
// count(<= 255) = N >= k.
inline int kth_order_statistic(const int32_t * H, int k, int P, int & L)
{
  if (L >= k) {        // answer is below P: walk down
    do {
      P--;
      L -= H[P];
    } while (L >= k);
  } else {             // answer is at or above P: walk up
    while (L + H[P] < k) {
      L += H[P];
      P++;
    }
  }
  return P;
}
}  // namespace

void OsCfar::validate(const OsCfarConfig & config)
{
  if (config.guard_cells_y < 0 || config.guard_cells_x < 0) {
    throw std::invalid_argument("CFAR guard cells must be >= 0");
  }
  if (config.training_cells_y < 0 || config.training_cells_x < 0) {
    throw std::invalid_argument("CFAR training cells must be >= 0");
  }
  if (config.training_cells_y == 0 && config.training_cells_x == 0) {
    throw std::invalid_argument("CFAR needs training cells on at least one axis");
  }
  if (!(config.false_alarm_rate > 0.0 && config.false_alarm_rate < 1.0)) {
    throw std::invalid_argument("CFAR false alarm rate must be in (0, 1)");
  }
  const int n = training_cell_count(
    config.guard_cells_x, config.guard_cells_y,
    config.guard_cells_x + config.training_cells_x,
    config.guard_cells_y + config.training_cells_y);
  if (config.kth_order_statistic < 1 || config.kth_order_statistic > n) {
    throw std::invalid_argument(
            "CFAR kth order statistic must be in [1, N] (N = " +
            std::to_string(n) + " training cells)");
  }
}

void OsCfar::configure(const OsCfarConfig & config)
{
  validate(config);
  config_ = config;
  outer_x_ = config.guard_cells_x + config.training_cells_x;
  outer_y_ = config.guard_cells_y + config.training_cells_y;
  n_training_ = training_cell_count(config.guard_cells_x, config.guard_cells_y, outer_x_, outer_y_);

  const int k = config.kth_order_statistic;
  double lo = 0.0;
  double hi = 1.0;
  while (os_pfa(n_training_, k, hi) > config.false_alarm_rate) {
    lo = hi;
    hi *= 2.0;
  }
  // Bracket width starts <= hi and halves each pass; 60 passes exhaust double precision.
  for (int i = 0; i < 60; i++) {
    const double mid = 0.5 * (lo + hi);
    (os_pfa(n_training_, k, mid) > config.false_alarm_rate ? lo : hi) = mid;
  }
  alpha_os_ = hi;

  for (int xk = 0; xk < 256; xk++) {
    // CUT is an integer, so CUT > threshold <=> CUT > floor(threshold). Saturating at 255 keeps
    // "never detect" (threshold >= 255): no uint8 CUT is > 255.
    const double threshold = std::max(alpha_os_ * xk, config.min_intensity);
    threshold_value_[xk] = static_cast<uint8_t>(std::min(std::floor(threshold), 255.0));
  }

  kernel_histogram_.fill(0);
}

void OsCfar::detect(const cv::Mat & src, cv::Mat & dst, cv::Mat * threshold)
{
  if (src.type() != CV_8UC1) {
    throw std::invalid_argument("CFAR expects a CV_8UC1 (mono8) image");
  }

  if (n_training_ <= 0) {
    throw std::logic_error("OS-CFAR detect() called before configure()");
  }
  if (2 * outer_y_ + 1 > std::numeric_limits<uint16_t>::max()) {
    throw std::invalid_argument("OS-CFAR window too tall for uint16 histograms");
  }

  const int rows = src.rows;
  const int cols = src.cols;
  dst.create(rows, cols, CV_8UC1);
  if (threshold) {
    threshold->create(rows, cols, CV_8UC1);
  }
  if (rows == 0 || cols == 0) {
    return;
  }

  // Border handling: alpha_os_ was solved for a fixed N, so every pixel must see exactly N
  // training cells. Pad once with BORDER_REFLECT_101 (mirror without repeating the edge pixel).
  // OpenCV reflects repeatedly, so images smaller than the window also work. All reads below go
  // through padded_ (including the CUT), so dst may safely alias src.
  // Output (i, j) has its window center (the CUT) at padded
  // (cy, cx) = (i + outer_y_, j + outer_x_); all window reads below are relative to (cy, cx).
  cv::copyMakeBorder(
    src, padded_, outer_y_, outer_y_, outer_x_, outer_x_, cv::BORDER_REFLECT_101);

  const int padded_cols = padded_.cols;
  const int win_h = 2 * outer_y_ + 1;
  const int guard_x = config_.guard_cells_x;
  const int guard_y = config_.guard_cells_y;
  const int k = config_.kth_order_statistic;
  const size_t padded_step = padded_.step[0];

  // Reallocates only when the padded width changes (image size or outer_x_ changed).
  col_hist_.assign(static_cast<size_t>(padded_cols), {});
  int32_t * const H = kernel_histogram_.data();

  // Section 3.3.1 (Perreault-Hebert distributive histograms): initialize one histogram per
  // padded column with the window rows of output row 0, i.e. padded rows [cy - outer_y_,
  // cy + outer_y_] for cy = outer_y_.
  for (int r = 0; r < win_h; r++) {
    const uint8_t * p = padded_.ptr<uint8_t>(r);
    for (int c = 0; c < padded_cols; c++) {
      col_hist_[c][p[c]]++;
    }
  }

  int P = 0;  // Pxk: previous k-th statistic, carried from the previous row's first pixel

  for (int i = 0; i < rows; i++) {
    const int cy = i + outer_y_;  // CUT row's index in the padded image

    // Section 3.3.1: move every column histogram down one row (2 ops per column).
    if (i > 0) {
      const uint8_t * leaving = padded_.ptr<uint8_t>(cy - outer_y_ - 1);
      const uint8_t * entering = padded_.ptr<uint8_t>(cy + outer_y_);
      for (int c = 0; c < padded_cols; c++) {
        col_hist_[c][leaving[c]]--;
        col_hist_[c][entering[c]]++;
      }
    }

    const uint8_t * cut_row = padded_.ptr<uint8_t>(cy);
    const uint8_t * guard_row0 = padded_.ptr<uint8_t>(cy - guard_y);
    uint8_t * dst_row = dst.ptr<uint8_t>(i); // destination and threshold matrix are not padded
    uint8_t * thr_row = threshold ? threshold->ptr<uint8_t>(i) : nullptr;

    // Section 3.3.2: kernel histogram for j = 0. Sum the outer-window column histograms,
    // then remove the guard rectangle (which contains the CUT) pixel by pixel.
    const int cx0 = outer_x_;  // CUT column in the padded image for j = 0
    std::fill(H, H + 256, 0);
    for (int c = cx0 - outer_x_; c <= cx0 + outer_x_; c++) {
      const auto & h = col_hist_[c];
      for (int l = 0; l < 256; l++) {
        H[l] += h[l];
      }
    }
    for (int r = 0; r <= 2 * guard_y; r++) {
      const uint8_t * p = guard_row0 + r * padded_step;
      for (int c = cx0 - guard_x; c <= cx0 + guard_x; c++) {
        H[p[c]]--;
      }
    }

    // Section 3.3.4: recompute L for the carried P, then search.
    int L = 0;
    for (int l = 0; l < P; l++) {
      L += H[l];
    }
    P = kth_order_statistic(H, k, P, L);
    const int row_start_P = P;

    // Section 3.3.5: detection.
    dst_row[0] = cut_row[cx0] > threshold_value_[P] ? 255 : 0;
    if (thr_row) {thr_row[0] = threshold_value_[P];}

    for (int j = 1; j < cols; j++) {
      const int cx = j + outer_x_;  // CUT column in the padded image

      // a. Sections 3.3.2-3.3.3: outer update H += hr - hl, with L updated for bins < P.
      const auto & hr = col_hist_[cx + outer_x_];      // entering column
      const auto & hl = col_hist_[cx - outer_x_ - 1];  // leaving column
      int dL = 0;
      for (int l = 0; l < P; l++) {
        const int d = static_cast<int>(hr[l]) - static_cast<int>(hl[l]);
        H[l] += d;
        dL += d;
      }
      for (int l = P; l < 256; l++) {
        H[l] += static_cast<int>(hr[l]) - static_cast<int>(hl[l]);
      }
      L += dL;

      // b. Guard correction (pixel-wise): the leaving guard column rejoins the training set,
      //    the entering guard column leaves it.
      const int c_guard_leave = cx - guard_x - 1;
      const int c_guard_enter = cx + guard_x;
      for (int r = 0; r <= 2 * guard_y; r++) {
        const uint8_t * p = guard_row0 + r * padded_step;
        const int v_back = p[c_guard_leave];
        H[v_back]++;
        L += (v_back < P);
        const int v_out = p[c_guard_enter];
        H[v_out]--;
        L -= (v_out < P);
      }

      // c. Section 3.3.4: k-th search with the breakdown point, starting from previous P.
      P = kth_order_statistic(H, k, P, L);

      // d. Section 3.3.5: detection. threshold_value_ already folds in alpha_os_ and
      //    min_intensity.
      dst_row[j] = cut_row[cx] > threshold_value_[P] ? 255 : 0;
      if (thr_row) {thr_row[j] = threshold_value_[P];}
    }

    P = row_start_P;  // next row starts from this row's first-pixel statistic
  }
}

}  // namespace sonar_processing::core
