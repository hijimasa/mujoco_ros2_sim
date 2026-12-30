#include "camera_renderer.hpp"

#include <cmath>
#include <cstdio>
#include <algorithm>
#include <cstdlib>
#include <cstring>

#ifdef MUJOCO_SIM_SENSORS_HAVE_EGL
#include <EGL/egl.h>
#include <EGL/eglext.h>
#endif
#ifdef MUJOCO_SIM_SENSORS_HAVE_JPEG
#include <jpeglib.h>
#endif

namespace mujoco_sim
{

CameraRenderer::CameraRenderer()
{
  mjv_defaultScene(&scene_);
  mjv_defaultOption(&option_);
  mjr_defaultContext(&render_context_);
  for (int g = 0; g < mjNGROUP; ++g)
  {
    option_.geomgroup[g] = 1;  // which shapes are drawn is said by 'hidden', not by their groups
  }
}

CameraRenderer::~CameraRenderer()
{
#ifdef MUJOCO_SIM_SENSORS_HAVE_EGL
  std::string why;
  if (context_ && makeCurrent(why))
  {
    if (resources_)
    {
      mjr_freeContext(&render_context_);
      mjv_freeScene(&scene_);
    }
    release();
    eglDestroyContext(static_cast<EGLDisplay>(display_), static_cast<EGLContext>(context_));
    eglTerminate(static_cast<EGLDisplay>(display_));
  }
#endif
}

void CameraRenderer::reserve(mjModel *model, int width, int height)
{
  model->vis.global.offwidth  = std::max(model->vis.global.offwidth, width);
  model->vis.global.offheight = std::max(model->vis.global.offheight, height);
}

#ifdef MUJOCO_SIM_SENSORS_HAVE_EGL
// An EGL display that needs no window system: Mesa's surfaceless platform, then a device
// (a GPU's driver without a display server), then whatever the default is.
static EGLDisplay openDisplay()
{
  const char *extensions = eglQueryString(EGL_NO_DISPLAY, EGL_EXTENSIONS);
  const auto  platform   = reinterpret_cast<PFNEGLGETPLATFORMDISPLAYEXTPROC>(eglGetProcAddress("eglGetPlatformDisplayEXT"));
  EGLint      major = 0, minor = 0;
  if (extensions && platform && std::strstr(extensions, "EGL_MESA_platform_surfaceless"))
  {
    const EGLDisplay display = platform(EGL_PLATFORM_SURFACELESS_MESA, EGL_DEFAULT_DISPLAY, nullptr);
    if (display != EGL_NO_DISPLAY && eglInitialize(display, &major, &minor))
    {
      return display;
    }
  }
  const auto devices_of = reinterpret_cast<PFNEGLQUERYDEVICESEXTPROC>(eglGetProcAddress("eglQueryDevicesEXT"));
  if (extensions && platform && devices_of && std::strstr(extensions, "EGL_EXT_platform_device"))
  {
    EGLDeviceEXT devices[8];
    EGLint       count = 0;
    devices_of(8, devices, &count);
    for (EGLint i = 0; i < count; ++i)
    {
      const EGLDisplay display = platform(EGL_PLATFORM_DEVICE_EXT, devices[i], nullptr);
      if (display != EGL_NO_DISPLAY && eglInitialize(display, &major, &minor))
      {
        return display;
      }
    }
  }
  const EGLDisplay display = eglGetDisplay(EGL_DEFAULT_DISPLAY);
  return (display != EGL_NO_DISPLAY && eglInitialize(display, &major, &minor)) ? display : EGL_NO_DISPLAY;
}
#endif

bool CameraRenderer::makeCurrent(std::string &why)
{
#ifdef MUJOCO_SIM_SENSORS_HAVE_EGL
  if (!tried_)
  {
    tried_ = true;
    const EGLDisplay display = openDisplay();
    if (display == EGL_NO_DISPLAY)
    {
      failure_ = "no EGL display can be opened";
    }
    else
    {
      const EGLint wanted[] = {EGL_SURFACE_TYPE, EGL_PBUFFER_BIT, EGL_RED_SIZE,        8,
                               EGL_GREEN_SIZE,   8,               EGL_BLUE_SIZE,       8,
                               EGL_DEPTH_SIZE,   24,              EGL_RENDERABLE_TYPE, EGL_OPENGL_BIT,
                               EGL_NONE};
      EGLConfig config;
      EGLint    count = 0;
      if (!eglChooseConfig(display, wanted, &config, 1, &count) || count < 1 || !eglBindAPI(EGL_OPENGL_API))
      {
        failure_ = "EGL has no OpenGL configuration";
      }
      else
      {
        const EGLContext context = eglCreateContext(display, config, EGL_NO_CONTEXT, nullptr);
        if (context == EGL_NO_CONTEXT)
        {
          failure_ = "no OpenGL context can be made";
        }
        else
        {
          display_ = display;
          context_ = context;
        }
      }
    }
  }
  if (!context_)
  {
    why = failure_;
    return false;
  }
  // The context is taken for this call and given back after it, so that the next call may
  // come from another thread (the stepping thread, or a service that steps).
  if (!eglMakeCurrent(static_cast<EGLDisplay>(display_), EGL_NO_SURFACE, EGL_NO_SURFACE, static_cast<EGLContext>(context_)))
  {
    why = "the OpenGL context cannot be made current";
    return false;
  }
  return true;
#else
  why = "the node was built without EGL";
  return false;
#endif
}

void CameraRenderer::release()
{
#ifdef MUJOCO_SIM_SENSORS_HAVE_EGL
  if (display_)
  {
    eglMakeCurrent(static_cast<EGLDisplay>(display_), EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
  }
#endif
}

// The context made current and the scene gathered as camera 'camera' sees it, without the
// shapes that are not for the eye.
bool CameraRenderer::gather(const mjModel *model, mjData *data, int camera, int width, int height,
                            const std::vector<char> &hidden, std::string &why)
{
  if (!makeCurrent(why))
  {
    return false;
  }
  if (made_for_ != generation_)
  {
    if (resources_)
    {
      mjr_freeContext(&render_context_);
      mjv_freeScene(&scene_);
    }
    mjv_makeScene(model, &scene_, static_cast<int>(model->ngeom) + 1000);
    mjr_makeContext(model, &render_context_, mjFONTSCALE_100);
    mjr_setBuffer(mjFB_OFFSCREEN, &render_context_);
#ifdef MUJOCO_SIM_SENSORS_HAVE_EGL
    if (device_.empty())
    {
      // glGetString(GL_RENDERER), by way of EGL (this file is not built against OpenGL itself).
      using GetString = const unsigned char *(*)(unsigned int);
      const auto get_string = reinterpret_cast<GetString>(eglGetProcAddress("glGetString"));
      const unsigned char *name = get_string ? get_string(0x1F01) : nullptr;
      device_ = name ? reinterpret_cast<const char *>(name) : "unknown";
    }
#endif
    resources_ = true;
    made_for_  = generation_;
  }
  if (render_context_.currentBuffer != mjFB_OFFSCREEN || width > render_context_.offWidth || height > render_context_.offHeight)
  {
    release();
    why = "no off-screen buffer of " + std::to_string(width) + " x " + std::to_string(height);
    return false;
  }
  mjvCamera view;
  mjv_defaultCamera(&view);
  view.type       = mjCAMERA_FIXED;
  view.fixedcamid = camera;
  mjv_updateScene(model, data, &option_, nullptr, &view, mjCAT_ALL, &scene_);
  // The shapes that are not for the eye are taken out of what was gathered.
  int kept = 0;
  for (int i = 0; i < scene_.ngeom; ++i)
  {
    const mjvGeom &geom = scene_.geoms[i];
    if (geom.objtype == mjOBJ_GEOM && geom.objid >= 0 && static_cast<size_t>(geom.objid) < hidden.size() &&
        hidden[static_cast<size_t>(geom.objid)])
    {
      continue;
    }
    if (kept != i)
    {
      scene_.geoms[kept] = geom;
    }
    ++kept;
  }
  scene_.ngeom = kept;
  return true;
}

// The gathered scene drawn and read back, the top row first.
void CameraRenderer::draw(int width, int height, std::vector<uint8_t> &rgb)
{
  const mjrRect viewport = {0, 0, width, height};
  mjr_render(viewport, &scene_, &render_context_);
  upside_down_.resize(static_cast<size_t>(3) * width * height);
  mjr_readPixels(upside_down_.data(), nullptr, viewport, &render_context_);
  // OpenGL's first row is the bottom one.
  rgb.resize(upside_down_.size());
  const size_t row = static_cast<size_t>(3) * width;
  for (int r = 0; r < height; ++r)
  {
    std::memcpy(rgb.data() + row * r, upside_down_.data() + row * (height - 1 - r), row);
  }
}

bool CameraRenderer::render(const mjModel *model, mjData *data, int camera, int width, int height,
                            const std::vector<char> &hidden, std::vector<uint8_t> &rgb, std::string &why)
{
  if (!gather(model, data, camera, width, height, hidden, why))
  {
    return false;
  }
  draw(width, height, rgb);
  release();
  return true;
}

// The faces of the cube in the camera's frame (x to the right, y up, z ahead): where each
// looks, and what is to the right and up in its picture.
namespace
{
struct Face
{
  float ahead[3], right[3], up[3];
};
const Face kFaces[6] = {
    {{0, 0, 1}, {1, 0, 0}, {0, 1, 0}},    // ahead
    {{1, 0, 0}, {0, 0, -1}, {0, 1, 0}},   // right
    {{-1, 0, 0}, {0, 0, 1}, {0, 1, 0}},   // left
    {{0, 1, 0}, {1, 0, 0}, {0, 0, -1}},   // up
    {{0, -1, 0}, {1, 0, 0}, {0, 0, 1}},   // down
    {{0, 0, -1}, {-1, 0, 0}, {0, 1, 0}},  // behind
};
}  // namespace

// Pixel i of the picture looks along d (in the camera's frame): the face of the cube that
// shows it and the place on that face.
static void place(FisheyeMap &map, size_t i, const double d[3])
{
  int    best  = 0;
  double along = -2.0;
  for (int f = 0; f < 6; ++f)
  {
    const double a = d[0] * kFaces[f].ahead[0] + d[1] * kFaces[f].ahead[1] + d[2] * kFaces[f].ahead[2];
    if (a > along)
    {
      along = a;
      best  = f;
    }
  }
  const Face  &face = kFaces[best];
  const double a    = (d[0] * face.right[0] + d[1] * face.right[1] + d[2] * face.right[2]) / along;
  const double b    = (d[0] * face.up[0] + d[1] * face.up[1] + d[2] * face.up[2]) / along;
  map.face[i]       = static_cast<int8_t>(best);
  map.x[i]          = static_cast<float>(0.5 * (a + 1.0) * map.face_size - 0.5);
  map.y[i]          = static_cast<float>(0.5 * (1.0 - b) * map.face_size - 0.5);
  map.used[best]    = true;
}

FisheyeMap makeFisheyeMap(int width, int height, double view_angle_rad)
{
  FisheyeMap map;
  map.width  = width;
  map.height = height;
  // As fine in the middle of the picture as the fisheye picture is there, no finer than the
  // Unity simulator's cube (1024).
  map.face_size = std::min(1024, std::max(64, static_cast<int>(std::ceil(2.0 * std::max(width, height) / view_angle_rad))));
  map.face.assign(static_cast<size_t>(width) * height, -1);
  map.x.assign(map.face.size(), 0.0f);
  map.y.assign(map.face.size(), 0.0f);
  for (int row = 0; row < height; ++row)
  {
    for (int col = 0; col < width; ++col)
    {
      const double u = 2.0 * (col + 0.5) / width - 1.0, v = 1.0 - 2.0 * (row + 0.5) / height;
      const double radius = std::sqrt(u * u + v * v);
      if (radius > 1.0)
      {
        continue;
      }
      const double theta = radius * 0.5 * view_angle_rad, phi = std::atan2(v, u);
      const double d[3]  = {std::sin(theta) * std::cos(phi), std::sin(theta) * std::sin(phi), std::cos(theta)};
      place(map, static_cast<size_t>(row) * width + col, d);
    }
  }
  return map;
}

// The whole surroundings: the columns go once around (the middle one ahead, the first and
// the last behind, left of the middle to the left), the rows from straight up to straight
// down, each by equal angles.
FisheyeMap makePanoramaMap(int width, int height)
{
  const double pi = 3.14159265358979;
  FisheyeMap   map;
  map.width     = width;
  map.height    = height;
  map.face_size = std::min(1024, std::max(64, static_cast<int>(std::ceil(std::max(width / pi, 2.0 * height / pi)))));
  map.face.assign(static_cast<size_t>(width) * height, -1);
  map.x.assign(map.face.size(), 0.0f);
  map.y.assign(map.face.size(), 0.0f);
  for (int row = 0; row < height; ++row)
  {
    const double b = pi * (1.0 - (row + 0.5) / height);  // from straight down
    for (int col = 0; col < width; ++col)
    {
      const double a    = 2.0 * pi * (col + 0.5) / width;
      const double d[3] = {-std::sin(a) * std::sin(b), -std::cos(b), -std::cos(a) * std::sin(b)};
      place(map, static_cast<size_t>(row) * width + col, d);
    }
  }
  return map;
}

bool CameraRenderer::renderFisheye(const mjModel *model, mjData *data, int camera, const FisheyeMap &map,
                                   const std::vector<char> &hidden, std::vector<uint8_t> &rgb, std::string &why)
{
  const int n = map.face_size;
  if (!gather(model, data, camera, n, n, hidden, why))
  {
    return false;
  }
  // The camera's frame in the world. The light at the camera would turn with each face and
  // show the cube's edges in the picture: it stays as it is for the face ahead.
  float ahead[3], up[3], right[3];
  for (int k = 0; k < 3; ++k)
  {
    ahead[k] = scene_.camera[0].forward[k];
    up[k]    = scene_.camera[0].up[k];
  }
  right[0] = ahead[1] * up[2] - ahead[2] * up[1];
  right[1] = ahead[2] * up[0] - ahead[0] * up[2];
  right[2] = ahead[0] * up[1] - ahead[1] * up[0];
  for (int i = 0; i < scene_.nlight; ++i)
  {
    scene_.lights[i].headlight = 0;
  }
  for (int f = 0; f < 6; ++f)
  {
    if (!map.used[f])
    {
      continue;
    }
    for (mjvGLCamera &view : scene_.camera)
    {
      for (int k = 0; k < 3; ++k)
      {
        view.forward[k] = kFaces[f].ahead[0] * right[k] + kFaces[f].ahead[1] * up[k] + kFaces[f].ahead[2] * ahead[k];
        view.up[k]      = kFaces[f].up[0] * right[k] + kFaces[f].up[1] * up[k] + kFaces[f].up[2] * ahead[k];
      }
      view.frustum_center = 0.0f;  // a quarter turn wide and high
      view.frustum_top    = view.frustum_near;
      view.frustum_bottom = -view.frustum_near;
      view.frustum_width  = view.frustum_near;
    }
    draw(n, n, faces_[f]);
  }
  release();

  rgb.assign(static_cast<size_t>(3) * map.width * map.height, 0);
  for (size_t i = 0; i < map.face.size(); ++i)
  {
    if (map.face[i] < 0)
    {
      continue;
    }
    // Between the four pixels around the place, by their shares.
    const uint8_t *source = faces_[map.face[i]].data();
    const float    x = std::min(std::max(map.x[i], 0.0f), static_cast<float>(n - 1));
    const float    y = std::min(std::max(map.y[i], 0.0f), static_cast<float>(n - 1));
    const int      x0 = std::min(static_cast<int>(x), n - 2 < 0 ? 0 : n - 2), y0 = std::min(static_cast<int>(y), n - 2 < 0 ? 0 : n - 2);
    const float    fx = x - x0, fy = y - y0;
    const uint8_t *p00 = source + 3 * (static_cast<size_t>(y0) * n + x0), *p01 = p00 + 3;
    const uint8_t *p10 = p00 + 3 * static_cast<size_t>(n), *p11 = p10 + 3;
    for (int c = 0; c < 3; ++c)
    {
      const float value = (1 - fy) * ((1 - fx) * p00[c] + fx * p01[c]) + fy * ((1 - fx) * p10[c] + fx * p11[c]);
      rgb[3 * i + c]    = static_cast<uint8_t>(value + 0.5f);
    }
  }
  return true;
}

std::vector<uint8_t> encodeJpeg(const std::vector<uint8_t> &rgb, int width, int height, int quality)
{
  std::vector<uint8_t> out;
#ifdef MUJOCO_SIM_SENSORS_HAVE_JPEG
  jpeg_compress_struct compress;
  jpeg_error_mgr       error;
  compress.err = jpeg_std_error(&error);
  jpeg_create_compress(&compress);
  unsigned char *buffer = nullptr;
  unsigned long  size   = 0;
  jpeg_mem_dest(&compress, &buffer, &size);
  compress.image_width      = static_cast<JDIMENSION>(width);
  compress.image_height     = static_cast<JDIMENSION>(height);
  compress.input_components = 3;
  compress.in_color_space   = JCS_RGB;
  jpeg_set_defaults(&compress);
  jpeg_set_quality(&compress, quality, TRUE);
  jpeg_start_compress(&compress, TRUE);
  while (compress.next_scanline < compress.image_height)
  {
    JSAMPROW row = const_cast<JSAMPROW>(rgb.data() + static_cast<size_t>(3) * width * compress.next_scanline);
    jpeg_write_scanlines(&compress, &row, 1);
  }
  jpeg_finish_compress(&compress);
  out.assign(buffer, buffer + size);
  jpeg_destroy_compress(&compress);
  std::free(buffer);
#else
  (void)rgb;
  (void)width;
  (void)height;
  (void)quality;
#endif
  return out;
}

}  // namespace mujoco_sim
