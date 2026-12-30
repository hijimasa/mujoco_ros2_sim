// What a camera of the model sees, as pixels: MuJoCo's OpenGL renderer drawing into a buffer
// off the screen, on an EGL context that needs no display (so the node stays headless).
// Built without EGL, or on a machine where no such context can be had, there are no images.
#pragma once

#include <mujoco/mujoco.h>

#include <cstdint>
#include <string>
#include <vector>

namespace mujoco_sim
{

// Where each pixel of a fisheye picture is found on the faces of a cube drawn around the
// camera: the lens is equidistant (the distance from the picture's middle grows with the
// angle from the camera's axis), the whole view angle reaching from edge to edge of the
// picture in both directions. What lies outside the view angle is black.
struct FisheyeMap
{
  int                 width{0}, height{0};
  int                 face_size{0};  // each face of the cube is this many pixels square
  bool                used[6]{false, false, false, false, false, false};  // ahead, right, left, up, down, behind
  std::vector<int8_t> face;          // of each pixel, -1 for black
  std::vector<float>  x, y;          // where on the face, in pixels from its top left corner
};
FisheyeMap makeFisheyeMap(int width, int height, double view_angle_rad);
// The same for a panorama: everything around the camera, by equal angles across and down.
FisheyeMap makePanoramaMap(int width, int height);

class CameraRenderer
{
public:
  CameraRenderer();
  ~CameraRenderer();
  CameraRenderer(const CameraRenderer &)            = delete;
  CameraRenderer &operator=(const CameraRenderer &) = delete;

  // The model was compiled anew: what was uploaded for the old one is dropped at the next render.
  void modelChanged() { ++generation_; }
  // What draws the pictures, as OpenGL names it ("D3D12 (AMD Radeon ..)" for a GPU under
  // WSL, "llvmpipe .." for the CPU); empty before the first picture.
  const std::string &device() const { return device_; }

  // One picture of camera 'camera' (its number in the model), 'width' by 'height', three
  // bytes a pixel, the top row first. 'hidden' says for each geom of the model whether it is
  // left out. May be called from any thread, one at a time. False with 'why' when there is
  // no picture (said once is enough: the reason does not change).
  bool render(const mjModel *model, mjData *data, int camera, int width, int height, const std::vector<char> &hidden,
              std::vector<uint8_t> &rgb, std::string &why);

  // The same camera with a fisheye lens: the faces of the cube that the picture needs are
  // drawn one after the other and the picture is put together from them.
  bool renderFisheye(const mjModel *model, mjData *data, int camera, const FisheyeMap &map, const std::vector<char> &hidden,
                     std::vector<uint8_t> &rgb, std::string &why);

  // The largest picture render() will be asked for: to be set in the model before the first
  // render after it was compiled (the off-screen buffer is made that large).
  static void reserve(mjModel *model, int width, int height);

private:
  bool makeCurrent(std::string &why);
  bool gather(const mjModel *model, mjData *data, int camera, int width, int height, const std::vector<char> &hidden,
              std::string &why);
  void draw(int width, int height, std::vector<uint8_t> &rgb);
  void release();

  void     *display_{nullptr}, *context_{nullptr};
  bool      tried_{false};
  std::string failure_;
  std::string device_;
  mjvScene   scene_;
  mjvOption  option_;
  mjrContext render_context_;
  bool       resources_{false};
  long       generation_{0}, made_for_{-1};
  std::vector<uint8_t> upside_down_;
  std::vector<uint8_t> faces_[6];
};

// The picture as a JPEG file's bytes; empty when the node was built without libjpeg.
std::vector<uint8_t> encodeJpeg(const std::vector<uint8_t> &rgb, int width, int height, int quality);

}  // namespace mujoco_sim
