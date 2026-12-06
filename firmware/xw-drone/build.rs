//! 构建脚本：从 esp-idf-sys 传播过来的元数据中取出配置/链接参数并输出给 Cargo。
fn main() {
    embuild::espidf::sysenv::output();
}
