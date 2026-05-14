#include <QApplication>
#include <QLabel>
#include <QPixmap>
#include <QHBoxLayout>
#include <QWidget>
#include <opencv2/opencv.hpp>

using namespace cv;
using namespace std;

// ==================== Qt 辅助：Mat 转 QImage ====================
QImage MatToQImage(const Mat &mat) {
    if (mat.type() == CV_8UC3) {
        Mat rgb;
        cvtColor(mat, rgb, COLOR_BGR2RGB);
        return QImage(rgb.data, rgb.cols, rgb.rows, rgb.step,
                      QImage::Format_RGB888).copy();
    }
    return QImage();
}

// ==================== Zhang‑Suen 骨架化 ====================
void zhangSuenThinning(const Mat &src, Mat &dst) {
    dst = src.clone();
    dst /= 255;
    Mat prev = Mat::zeros(dst.size(), CV_8UC1);
    Mat diff;

    do {
        Mat marker = Mat::zeros(dst.size(), CV_8UC1);

        for (int r = 1; r < dst.rows - 1; ++r) {
            for (int c = 1; c < dst.cols - 1; ++c) {
                if (dst.at<uchar>(r, c) != 1) continue;
                uchar p2 = dst.at<uchar>(r-1, c);
                uchar p3 = dst.at<uchar>(r-1, c+1);
                uchar p4 = dst.at<uchar>(r, c+1);
                uchar p5 = dst.at<uchar>(r+1, c+1);
                uchar p6 = dst.at<uchar>(r+1, c);
                uchar p7 = dst.at<uchar>(r+1, c-1);
                uchar p8 = dst.at<uchar>(r, c-1);
                uchar p9 = dst.at<uchar>(r-1, c-1);
                int A = (!p2 && p3) + (!p3 && p4) + (!p4 && p5) + (!p5 && p6) +
                        (!p6 && p7) + (!p7 && p8) + (!p8 && p9) + (!p9 && p2);
                int B = p2 + p3 + p4 + p5 + p6 + p7 + p8 + p9;
                if (B >= 2 && B <= 6 && A == 1 &&
                    p2 * p4 * p6 == 0 && p4 * p6 * p8 == 0) {
                    marker.at<uchar>(r, c) = 1;
                }
            }
        }
        dst -= marker;

        marker = Mat::zeros(dst.size(), CV_8UC1);

        for (int r = 1; r < dst.rows - 1; ++r) {
            for (int c = 1; c < dst.cols - 1; ++c) {
                if (dst.at<uchar>(r, c) != 1) continue;
                uchar p2 = dst.at<uchar>(r-1, c);
                uchar p3 = dst.at<uchar>(r-1, c+1);
                uchar p4 = dst.at<uchar>(r, c+1);
                uchar p5 = dst.at<uchar>(r+1, c+1);
                uchar p6 = dst.at<uchar>(r+1, c);
                uchar p7 = dst.at<uchar>(r+1, c-1);
                uchar p8 = dst.at<uchar>(r, c-1);
                uchar p9 = dst.at<uchar>(r-1, c-1);
                int A = (!p2 && p3) + (!p3 && p4) + (!p4 && p5) + (!p5 && p6) +
                        (!p6 && p7) + (!p7 && p8) + (!p8 && p9) + (!p9 && p2);
                int B = p2 + p3 + p4 + p5 + p6 + p7 + p8 + p9;
                if (B >= 2 && B <= 6 && A == 1 &&
                    p2 * p4 * p8 == 0 && p2 * p6 * p8 == 0) {
                    marker.at<uchar>(r, c) = 1;
                }
            }
        }
        dst -= marker;
        dst.copyTo(prev);
    } while (countNonZero(dst != prev) > 0);

    dst *= 255;
}

// ==================== 8邻域追踪一个线段 ====================
vector<Point> traceSegment(Mat &skeleton, Point start) {
    vector<Point> seg;
    Mat visited = Mat::zeros(skeleton.size(), CV_8UC1);
    seg.push_back(start);
    visited.at<uchar>(start) = 1;
    skeleton.at<uchar>(start) = 0;

    while (true) {
        Point cur = seg.back();
        bool found = false;
        for (int dy = -1; dy <= 1; ++dy) {
            for (int dx = -1; dx <= 1; ++dx) {
                if (dx == 0 && dy == 0) continue;
                int nx = cur.x + dx, ny = cur.y + dy;
                if (nx >= 0 && nx < skeleton.cols && ny >= 0 && ny < skeleton.rows) {
                    if (skeleton.at<uchar>(ny, nx) == 255 && visited.at<uchar>(ny, nx) == 0) {
                        seg.push_back(Point(nx, ny));
                        visited.at<uchar>(ny, nx) = 1;
                        skeleton.at<uchar>(ny, nx) = 0;
                        found = true;
                        break;
                    }
                }
            }
            if (found) break;
        }
        if (!found) break;
    }
    return seg;
}

// ==================== 提取所有线段 ====================
vector<vector<Point>> extractAllSegments(Mat skeleton) {
    vector<vector<Point>> segments;
    for (int y = 0; y < skeleton.rows; ++y) {
        for (int x = 0; x < skeleton.cols; ++x) {
            if (skeleton.at<uchar>(y, x) == 255) {
                vector<Point> seg = traceSegment(skeleton, Point(x, y));
                if (seg.size() > 1)
                    segments.push_back(seg);
            }
        }
    }
    return segments;
}

// ==================== 一维牛顿插值 ====================
double newtonInterpolate(const vector<double>& t, const vector<double>& f, double x) {
    size_t n = t.size();
    vector<double> diff = f;   // 差商表

    for (size_t j = 1; j < n; ++j) {
        for (size_t i = n - 1; i >= j; --i) {
            diff[i] = (diff[i] - diff[i-1]) / (t[i] - t[i-j]);
        }
    }

    double result = diff[n-1];
    for (int i = static_cast<int>(n)-2; i >= 0; --i) {
        result = result * (x - t[i]) + diff[i];
    }
    return result;
}

// ==================== 二维牛顿插值 ====================
Point2d interpolatePointNewton(const vector<Point>& pts, double t) {
    size_t n = pts.size();
    if (n < 2) return Point2d(pts[0].x, pts[0].y);

    vector<double> ts(n, 0.0);
    vector<double> xs(n), ys(n);
    for (size_t i = 0; i < n; ++i) {
        xs[i] = pts[i].x;
        ys[i] = pts[i].y;
        if (i > 0) {
            double dx = pts[i].x - pts[i-1].x;
            double dy = pts[i].y - pts[i-1].y;
            ts[i] = ts[i-1] + sqrt(dx*dx + dy*dy);
        }
    }

    double x = newtonInterpolate(ts, xs, t);
    double y = newtonInterpolate(ts, ys, t);
    return Point2d(x, y);
}

// ==================== 连接线段并牛顿插值补断 ====================
vector<Point> connectAndInterpolate(vector<vector<Point>>& segments, int maxGap = 20) {
    if (segments.empty()) return {};
    if (segments.size() == 1) return segments[0];

    bool changed = true;
    while (changed) {
        changed = false;
        for (size_t i = 0; i < segments.size(); ++i) {
            if (segments[i].empty()) continue;
            Point tail_i = segments[i].back();

            double minDist = maxGap;
            int best_j = -1;
            bool connect_tail_to_head = false;

            for (size_t j = 0; j < segments.size(); ++j) {
                if (i == j || segments[j].empty()) continue;
                Point head_j = segments[j].front();
                Point tail_j = segments[j].back();

                double d1 = norm(tail_i - head_j);
                if (d1 < minDist) {
                    minDist = d1;
                    best_j = static_cast<int>(j);
                    connect_tail_to_head = true;
                }
                double d2 = norm(tail_i - tail_j);
                if (d2 < minDist) {
                    minDist = d2;
                    best_j = static_cast<int>(j);
                    connect_tail_to_head = false;
                }
            }

            if (best_j != -1) {
                vector<Point> controls;
                //每侧仅取2个控制点，低阶插值避免振荡
                int take_i = min(2, static_cast<int>(segments[i].size()));
                for (int k = static_cast<int>(segments[i].size()) - take_i; k < static_cast<int>(segments[i].size()); ++k)
                    controls.push_back(segments[i][k]);

                vector<Point> segment_j = segments[best_j];
                if (!connect_tail_to_head)
                    reverse(segment_j.begin(), segment_j.end());

                int take_j = min(2, static_cast<int>(segment_j.size()));
                for (int k = 0; k < take_j; ++k)
                    controls.push_back(segment_j[k]);

                double gapDist = norm(tail_i - (connect_tail_to_head ? segments[best_j].front() : segments[best_j].back()));
                int numInterp = max(2, static_cast<int>(gapDist));

                vector<double> ts;
                ts.push_back(0.0);
                for (size_t k = 1; k < controls.size(); ++k)
                    ts.push_back(ts.back() + sqrt(pow(controls[k].x - controls[k-1].x, 2) +
                                                  pow(controls[k].y - controls[k-1].y, 2)));

                double tStart = ts[take_i - 1];
                double tEnd   = ts[take_i];
                vector<Point> interpPoints;
                for (int p = 1; p <= numInterp; ++p) {
                    double t = tStart + (tEnd - tStart) * p / (numInterp + 1);
                    Point2d pt = interpolatePointNewton(controls, t);
                    interpPoints.push_back(Point(cvRound(pt.x), cvRound(pt.y)));
                }

                vector<Point> merged;
                merged.insert(merged.end(), segments[i].begin(), segments[i].end());
                merged.insert(merged.end(), interpPoints.begin(), interpPoints.end());
                merged.insert(merged.end(), segment_j.begin(), segment_j.end());

                segments[i] = merged;
                segments.erase(segments.begin() + best_j);
                changed = true;
                break;
            }
        }
    }

    vector<Point> finalCurve;
    for (auto &seg : segments)
        finalCurve.insert(finalCurve.end(), seg.begin(), seg.end());
    return finalCurve;
}


// ==================== 主函数 ====================
int main(int argc, char *argv[]) {
    QApplication app(argc, argv);

    // 1. 读取图片（确保路径正确）
    Mat colorImg = imread("I:/photousing/XIANXIAN.png", IMREAD_COLOR);
    if (colorImg.empty()) {
        qCritical("无法读取图片！");
        return -1;
    }

    // 2. 优化预处理：过滤噪声、提取纯净黑线
    Mat gray, binary;
    cvtColor(colorImg, gray, COLOR_BGR2GRAY);

    // 稍微模糊去锯齿
    GaussianBlur(gray, gray, Size(3, 3), 0);

    //  黑线周围可能有抗锯齿的灰边，阈值调到120能提取更完整的线
    threshold(gray, binary, 120, 255, THRESH_BINARY_INV);


    // 原来的 MORPH_OPEN 会吃掉细线。改用 MORPH_CLOSE 可以帮助连接距离极近(1-2像素)的断点
    Mat kernel = getStructuringElement(MORPH_RECT, Size(2, 2));
    morphologyEx(binary, binary, MORPH_CLOSE, kernel);

    // 提取骨架
    Mat skeleton;
    zhangSuenThinning(binary, skeleton);

    Mat skelCopy = skeleton.clone();
    vector<vector<Point>> segments = extractAllSegments(skelCopy);


    // 原图是虚线，线段比较短。把 50 改为 5，只过滤真正的噪点(几个像素的点)
    vector<vector<Point>> filteredSegments;
    for (auto &seg : segments) {
        double length = arcLength(seg, false);
        if (length > 5) {
            filteredSegments.push_back(seg);
        }
    }
    segments = filteredSegments;

    // 原图缺口比较大，20可能不够。增大到 150 以确保能跨越缺口寻找下一段线
    vector<Point> completedCurve = connectAndInterpolate(segments, 150);

    // 4. 生成纯净黑线输出（白底+黑曲线）
    Mat resultImg = Mat::zeros(colorImg.size(), CV_8UC3);
    resultImg.setTo(Scalar(255, 255, 255)); // 纯白背景

    // 绘制黑色曲线，线宽2
    if (!completedCurve.empty()) {
        for (size_t i = 0; i + 1 < completedCurve.size(); ++i) {
            line(resultImg, completedCurve[i], completedCurve[i+1], Scalar(0, 0, 0), 2, LINE_AA);
        }
    } else {
        qWarning("未能提取到任何曲线！请检查图像路径或二值化效果。");
    }

    // 5. Qt 显示纯黑线结果
    QWidget window;
    window.setWindowTitle("补全后的平滑黑线");
    QHBoxLayout *layout = new QHBoxLayout(&window);
    QLabel *label = new QLabel;
    label->setPixmap(QPixmap::fromImage(MatToQImage(resultImg)));
    label->setScaledContents(true);
    label->setFixedSize(colorImg.cols, colorImg.rows); // 按原图比例显示
    layout->addWidget(label);
    window.setLayout(layout);
    window.show();

    return app.exec();
}
