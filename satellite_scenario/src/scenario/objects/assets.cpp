// Перенос конструкторов so_conicalsensor.jl, so_transmitter.jl,
// so_receiver.jl, so_access.jl, so_link.jl, so_fieldofview.jl, so_eclipse.jl.
// Все значения по умолчанию совпадают с именованными аргументами Julia.
#include "scenario/objects/assets.h"

namespace scenario {

ConicalSensor::ConicalSensor(const Options& options)
    : id_(options.id),
      max_view_angle_(options.max_view_angle) {
  states_.position_history = options.position_history;
  states_.position_itrf_history = options.position_itrf_history;
  states_.velocity_history = options.velocity_history;
  states_.velocity_itrf_history = options.velocity_itrf_history;
  states_.attitude_history = options.attitude_history;
  states_.itrf2body_transform_history = options.itrf2body_transform_history;
}

Transmitter::Transmitter(const Options& options)
    : id_(options.id),
      frequency_(options.frequency),
      bit_rate_(options.bit_rate),
      power_(options.power),
      system_loss_(options.system_loss) {
  antenna_block_.antenna_type = options.antenna_type;
  antenna_block_.antenna_pattern_resolution = options.antenna_pattern_resolution;
  antenna_block_.antenna = options.antenna;
}

Receiver::Receiver(const Options& options)
    : id_(options.id),
      gain_to_noise_temperature_ratio_(options.gain_to_noise_temperature_ratio),
      required_eb_no_(options.required_eb_no),
      system_loss_(options.system_loss),
      pre_receiver_loss_(options.pre_receiver_loss) {
  antenna_block_.antenna_type = options.antenna_type;
  antenna_block_.antenna_pattern_resolution = options.antenna_pattern_resolution;
  antenna_block_.antenna = options.antenna;
}

Access::Access(const Options& options)
    : id_(options.id),
      sequence_(options.sequence),
      node_type_(options.node_type),
      status_(options.status),
      num_intervals_(options.num_intervals) {}

Link::Link(const Options& options)
    : id_(options.id),
      sequence_(options.sequence),
      node_type_(options.node_type),
      status_(options.status),
      num_intervals_(options.num_intervals) {}

FieldOfView::FieldOfView(const Options& options)
    : id_(options.id),
      source_id_(options.source_id),
      status_(options.status),
      previous_status_(options.previous_status),
      num_contour_points_(options.num_contour_points),
      num_intervals_(options.num_intervals) {
  // Julia: Contour = zeros(NumContourPoints, 3)
  contour_.Resize(static_cast<std::size_t>(num_contour_points_), 3);
}

Eclipse::Eclipse(const Options& options)
    : id_(options.id),
      source_id_(options.source_id),
      source_type_(options.source_type),
      eclipse_model_(options.eclipse_model),
      include_lunar_eclipse_(options.include_lunar_eclipse),
      earth_status_(options.earth_status),
      lunar_status_(options.lunar_status),
      earth_eclipse_type_(options.earth_eclipse_type),
      lunar_eclipse_type_(options.lunar_eclipse_type),
      previous_status_(options.previous_status),
      num_intervals_(options.num_intervals) {}

}  // namespace scenario
