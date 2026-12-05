//! Lists the VORs heard at the start of a recording:
//! `find_vors <recording> <sample rate> <centre MHz> [format]`.
fn main() {
    let args: Vec<String> = std::env::args().collect();
    let format = args
        .get(4)
        .map_or(voracious::IqFormat::Cf32, |f| f.parse().expect("format"));
    let found = voracious::receiver::find_vors(
        std::path::Path::new(&args[1]),
        args[2].parse().expect("sample rate"),
        args[3].parse().expect("centre MHz"),
        format,
    )
    .expect("readable recording");
    for vor in found {
        println!(
            "{:.2} MHz  carrier {:.0} dB  9960 Hz {:.0} dB",
            vor.frequency_mhz, vor.carrier_db, vor.subcarrier_db
        );
    }
}
