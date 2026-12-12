/** Build the disclosure rows for the selected telemetry level in display order. */
export function reviewRows(review) {
  const rows = [['Availability', review.availability]];
  if (review.preview_level === 'LOW') {
    const labels = {hardware_feedback: 'Hardware feedback', esc_heat: 'Motor controller temperature',
                    gnss_position: 'GNSS position quality'};
    rows.push(['Aggregation leader', review.aggregators?.[0] || 'Unconfigured'],
              ['Aggregation helper', review.aggregators?.[1] || 'Unconfigured']);
    for (const [name, bands] of Object.entries(review.metrics)) {
      rows.push([labels[name] || name, bands.map(band => band.replaceAll('_', ' ')).join(' / ')]);
    }
    rows.push(['Minimum batch size', review.thresholds.reports + ' reports'],
              ['Minimum count for each published category', review.thresholds.per_cell + ' reports'],
              ['Aggregation window', review.thresholds.window_seconds / 3600 + ' hours'],
              ['Aggregate retention', review.expiry.aggregate_low_days + ' days']);
  } else if (review.preview_level === 'FULL') {
    rows.push(['Receiver', review.destination || 'Unconfigured'],
              ['Received report retention', review.expiry.received_full_days + ' days']);
  }
  if (review.preview_level !== 'NONE') {
    rows.push(['Relay', review.relay || 'Unconfigured'],
              ['Pending report expiry', review.expiry.pending_hours + ' hours']);
  }
  return rows;
}
