#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error + Send + Sync>> {
    let session = zenoh::open(zenoh::Config::default()).await?;
    let subscriber = session.declare_subscriber("rt/cerebri/out/odometry").await?;
    println!("Waiting for messages on rt/cerebri/out/odometry...");
    loop {
        let sample = subscriber.recv_async().await?;
        println!("Received {} bytes", sample.payload().len());
    }
}
